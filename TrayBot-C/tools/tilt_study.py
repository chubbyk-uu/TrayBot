"""逐一重跑因 35° 终止的工况。只在越界后继续积分，保留原判负并验证越界前回放。"""
import argparse
import csv
import hashlib
import json
import shlex
import shutil
import subprocess
import tempfile
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from run_paths import new_run_target

import numpy as np

from generalization import manifest
from reproduce import ROOT, options
from roads import problems
from v21 import cases


def rows(path):
    with path.open() as f:
        yield from csv.DictReader(f, delimiter="\t")


def trials(paired=None, side="old"):
    base = cases()
    if paired is None:
        for r in rows(ROOT / "reference/v21-road.tsv"):
            if r["end"] == "tilt":
                cmd = options(r["id"])
                cmd[3] = "mpc21"
                yield ("original", r["id"], cmd, int(r["log_frames"]), r["replay_sha256"],
                       base[r["id"]]["model_sha256"])
        return
    blind = manifest()
    for r in rows(paired):
        if r[side + "_end"] != "tilt":
            continue
        key = r["id"]
        cmd = blind[key] if key in blind else options(key)
        cmd[3] = "mpc21"
        if cmd != shlex.split(r["cmd"]):
            raise ValueError(f"{key} 与已冻结命令不同")
        yield (r["group"], key, cmd, int(r[side + "_log_frames"]),
               r[side + "_replay_sha256"], r["model_sha256"])


def check_prefix(data, frames, count, digest):
    size, extra = divmod(len(data) - 8, frames)
    if (data[:8] != b"TBV1REP1" or extra or size <= 0 or not 0 < count <= frames or
            hashlib.sha256(data[:8 + count * size]).hexdigest() != digest):
        raise ValueError("与越界前原始轨迹不同")


def measure(path, frames, count, *, wheel_limit=None):
    with path.open() as f:
        keys = f.readline().strip().split(",")
        names = ["end_us", "lean", "pitch", "roll", "ball_x", "ball_y",
                 "wheel_touch_L", "wheel_touch_R"]
        names.extend(f"{prefix}_{axis}" for prefix in ("req", "lim") for axis in "LRPT")
        cols = [keys.index(k) for k in names]
        data = np.loadtxt(f, delimiter=",", usecols=cols, ndmin=2)
    if not len(data) or not np.all(np.isfinite(data)) or not 0 < count <= frames:
        raise ValueError("遥测缺失或含非有限值")
    time, lean, pitch, roll, x, y, left, right = data[:, :8].T
    dt = time[0]
    if len(time) != frames or not np.all(time == dt * np.arange(1, frames + 1)):
        raise ValueError("遥测记录不连续")
    i = count - 1
    lean = np.degrees(lean)
    radius = np.hypot(x, y) * 1000
    above = lean > 35
    if not above[i] or np.any(above[:i]):
        raise ValueError("越界时刻不一致")
    below = np.flatnonzero(lean[i:] <= 35)
    past = max(0, i - round(10000 / dt))
    # Each end_us stamps the state after the applied interval. Include the
    # interval that crossed the threshold and no command from after the event.
    window = slice(max(0, count - round(150000 / dt)), count)
    clipped = np.abs(data[window, 8:12] - data[window, 12:16]) > 1e-8
    touch = left[window] + right[window]
    pre = dict(window_ms=len(touch) * dt / 1000,
               no_contact_ms=np.count_nonzero(touch == 0) * dt / 1000,
               one_contact_ms=np.count_nonzero(touch == 1) * dt / 1000,
               wheel_clip_ms=np.any(clipped[:, :2], axis=1).sum() * dt / 1000,
               both_wheels_clip_ms=np.all(clipped[:, :2], axis=1).sum() * dt / 1000,
               gimbal_clip_ms=np.any(clipped[:, 2:], axis=1).sum() * dt / 1000)
    if wheel_limit is not None:
        # Count left and right independently. A clipped wheel in the air
        # cannot supply tractive force. Ground contact alone does not rule out slip.
        contact = data[window, 6:8] > 0
        reduced = np.abs(data[window, 12:14]) < wheel_limit - 1e-7
        for key, mask in (("air", ~contact), ("derated", contact & reduced),
                          ("rated", contact & ~reduced)):
            pre[f"clip_{key}_wheel_ms"] = int((clipped[:, :2] & mask).sum()) * dt / 1000
        if not np.isclose(sum(pre[f"clip_{k}_wheel_ms"] for k in ("air", "derated", "rated")),
                          pre["wheel_clip_ms"] + pre["both_wheels_clip_ms"]):
            raise ValueError("逐轮限幅时间不守恒")
    return dict(**pre, first_35_us=int(time[i]), over_35_ms=above.sum().item() * dt / 1000,
                after_35_ms=(time[-1] - time[i]) / 1000, over_45_ms=np.sum(lean > 45) * dt / 1000,
                return_35_ms=float(below[0] * dt / 1000) if len(below) else None,
                pitch_deg=np.degrees(pitch[i]), roll_deg=np.degrees(roll[i]),
                lean_rate_dps=(lean[i] - lean[past]) * 1e6 / (time[i] - time[past]) if i else None,
                ball_at_35_mm=radius[i], peak_to_35_mm=radius[:count].max(),
                final_lean_deg=lean[-1], last_second_lean_deg=lean[time > time[-1] - 1e6].max())


def trial(args, item):
    group, name, cmd, count, digest, model = item
    with tempfile.TemporaryDirectory(dir=args.tmp) as work:
        out = Path(work) / "trial"
        res = subprocess.run([args.exe, *cmd, "--hardware", "base", "--legacy-sensors", "--observe-tilt", "--out", out],
                             cwd=ROOT)
        try:
            m = json.loads((out / "metrics.json").read_text())
            study = m["tilt_study"]
            frames = m["log_frames"]
            if (res.returncode != 1 or not m["valid"] or m["pass"] or m["log_drops"] or
                    frames != m["counts"]["physics"] or m["model_sha256"] != model or
                    hashlib.sha256((out / "model.xml").read_bytes()).hexdigest() != model or
                    study["other_checks_pass"] != (not problems(m))):
                raise ValueError("评分、模型或记录异常")
            data = (out / "replay.bin").read_bytes()
            if hashlib.sha256(data).hexdigest() != m["replay_sha256"]:
                raise ValueError("完整回放摘要不一致")
            check_prefix(data, frames, count, digest)
            measures = measure(out / "telemetry.csv", frames, count)
            if round(study["first_35_s"] * 1e6) != measures["first_35_us"]:
                raise ValueError("越界事件与回放不同步")
            return dict(group=group, id=name, cmd=shlex.join(cmd), end=m["end"],
                        other_checks_pass=study["other_checks_pass"], issues="|".join(problems(m)),
                        peak_deg=m["max_tilt_deg"], ball_peak_mm=m["ball_peak_mm"],
                        ball_rms_mm=m["ball_rms_mm"], model_sha256=model, prefix_sha256=digest,
                        replay_sha256=m["replay_sha256"], **measures)
        except Exception as error:
            shutil.copytree(out, args.out / ("failed-" + digest[:16]), dirs_exist_ok=True)
            raise ValueError(name) from error


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    p.add_argument("--paired", type=Path, help="本地冻结候选配对表 paired.tsv")
    p.add_argument("--side", choices=["old", "new"], default="old")
    p.add_argument("--jobs", type=int, default=8)
    p.add_argument("--tmp", type=Path)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    if (not new_run_target(args.out) or args.jobs < 1 or
            (args.side == "new" and not args.paired)):
        p.error("使用 run 下的新目录，候选版需提供配对表")
    args.exe = args.exe.resolve()
    tasks = list(trials(args.paired, args.side))
    if not tasks or len(set(t[1] for t in tasks)) != len(tasks):
        p.error("工况为空或重复")
    args.out.mkdir(parents=True)
    with ThreadPoolExecutor(args.jobs) as pool:
        results = list(pool.map(lambda t: trial(args, t), tasks))
    with (args.out / "cases.csv").open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
    report = {}
    for group in sorted(set(r["group"] for r in results)):
        part = [r for r in results if r["group"] == group]
        report[group] = dict(cases=len(part), end=Counter(r["end"] for r in part),
                             over_45=sum(1 for r in part if r["over_45_ms"] > 0),
                             returned=sum(r["return_35_ms"] is not None for r in part),
                             other_checks_pass=sum(r["other_checks_pass"] for r in part),
                             median_pre_ms={k: float(np.median([r[k] for r in part])) for k in
                                            ("window_ms", "no_contact_ms", "one_contact_ms",
                                             "wheel_clip_ms", "both_wheels_clip_ms", "gimbal_clip_ms")},
                             median_after_35_ms=float(np.median([r["after_35_ms"] for r in part])))
    (args.out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(report)


if __name__ == "__main__":
    main()
