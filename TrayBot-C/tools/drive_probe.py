"""对原清单全部 35° 终止局继续积分，另测三条假想的轮端曲线，禁止回填正式成绩。"""
import argparse
import csv
import hashlib
import itertools
import json
import math
import shlex
import shutil
import subprocess
import tempfile
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import median

from run_paths import new_run_target

from reproduce import ROOT, options
from roads import problems
from tilt_study import check_prefix, measure
from v21 import cases

PROBES = {"nominal": (6, 320, 420), "torque": (8, 320, 420),
          "speed": (6, 420, 560), "both": (8, 420, 560)}


def select(path, name):
    plan = path.with_name("plan.json")
    if plan.is_file():
        spec = json.loads(plan.read_bytes())["spec"]
        if spec.get("wheel_motor", {}).get("continuous") != 6:
            raise ValueError("该诊断需要以每轮 6 N·m 为起点的 cases.csv")
    with path.open() as f:
        rows = list(csv.DictReader(f))
    if len(rows) != len(cases()) or {r["id"] for r in rows} != cases().keys():
        raise ValueError("请使用完整的硬件回归表")
    tasks = []
    for row in rows:
        cmd = options(row["id"])
        cmd[3] = "mpc21"
        cmd.extend(["--hardware", name])
        recorded = shlex.split(row["cmd"])
        # This diagnostic is defined relative to the original 6 Nm hardware study.
        explicit = cmd + ["--wheel-nm", "6"] if name == "d250" else cmd
        if recorded not in (cmd, explicit):
            raise ValueError(f"清单或硬件不一致 {row['id']}")
        if row["end"] == "tilt":
            tasks.append((row, explicit + (["--legacy-sensors"] if row.get("sensor_version", "1") == "1" else [])))
    return tasks


def trial(args, job):
    (source, cmd), mode = job
    name = source["id"]
    extra = [] if mode == "nominal" else ["--probe-drive", mode]
    with tempfile.TemporaryDirectory(dir=args.tmp) as work:
        path = Path(work) / "trial"
        result = subprocess.run([args.exe, *cmd, "--observe-tilt", *extra, "--out", path], cwd=ROOT)
        try:
            m = json.loads((path / "metrics.json").read_bytes())
            study, meta = m["tilt_study"], m["trial"]
            data = (path / "replay.bin").read_bytes()
            frames = m["log_frames"]
            torque, knee, no_load = PROBES[mode]
            given = meta.get("wheel_curve_rpm", [320., 420.])
            if (not m["valid"] or m["log_drops"] or frames != m["counts"]["physics"] or
                    result.returncode != int(not m["pass"]) or meta.get("drive_probe", "nominal") != mode or
                    meta["hardware"] != args.hardware or meta["continuous_Nm"] != [torque, torque, 4, 4] or
                    any(not math.isclose(x, y) for x, y in zip(given, (knee, no_load), strict=True)) or
                    any(abs(x) > y + 1e-8 for x, y in zip(m["peak_Nm"], meta["continuous_Nm"], strict=True)) or
                    hashlib.sha256(data).hexdigest() != m["replay_sha256"] or
                    hashlib.sha256((path / "model.xml").read_bytes()).hexdigest() != m["model_sha256"] or
                    study["other_checks_pass"] != (not problems(m)) or
                    m["pass"] != (study["first_35_s"] is None and study["other_checks_pass"])):
                raise ValueError("仿真、曲线、打分或轨迹校验异常")
            info = {}
            if mode == "nominal":
                if m["model_sha256"] != source["model_sha256"]:
                    raise ValueError("模型已变更")
                n = int(source["log_frames"])
                check_prefix(data, frames, n, source["replay_sha256"])
                info = measure(path / "telemetry.csv", frames, n, wheel_limit=torque)
                if round(study["first_35_s"] * 1e6) != info["first_35_us"]:
                    raise ValueError("越界时刻不同步")
            return dict(id=name, mode=mode, kind=source["kind"], end=m["end"], passed=m["pass"],
                        first35=study["first_35_s"], other_pass=study["other_checks_pass"],
                        first_violation=m.get("first_violation"), issues="|".join(problems(m)),
                        peak_mm=m["ball_peak_mm"], peak_deg=m["max_tilt_deg"],
                        entry=m["road"]["entry_mps"], speed_mae=m["speed_mae"], yaw_mae=m["yaw_mae"],
                        ground=m.get("ground_contact", {}).get("geom"), model=m["model_sha256"],
                        replay=m["replay_sha256"], **info)
        except Exception:
            shutil.copytree(work, args.out / "invalid" / mode / name)
            raise


def report(rows):
    summary = {}
    for mode in PROBES:
        group = [r for r in rows if r["mode"] == mode]
        stable = [r for r in group if r["end"] == "time" and r["first35"] is None]
        summary[mode] = dict(count=len(group), end=Counter(r["end"] for r in group),
                             never_crossed=sum(r["first35"] is None for r in group),
                             finished_under_35=len(stable), passed=sum(r["passed"] for r in group),
                             other_pass=sum(r["other_pass"] for r in group),
                             stable_by_kind=Counter(r["kind"] for r in stable))
        if mode == "nominal" and group:
            summary[mode].update(
                returned=sum(r["return_35_ms"] is not None for r in group),
                over45=sum(1 for r in group if r["over_45_ms"] > 0),
                clip_wheel_ms={k: sum(r[f"clip_{k}_wheel_ms"] for r in group)
                               for k in ("air", "derated", "rated")},
                median_ms={k: median(r[k] for r in group) for k in (
                    "after_35_ms", "wheel_clip_ms", "both_wheels_clip_ms", "no_contact_ms", "one_contact_ms")})
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--hardware", required=True)
    p.add_argument("--source", type=Path, required=True, help="该车型原 2619 局的 cases.csv")
    p.add_argument("--exe", type=Path, default=ROOT/"build/traybot")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--tmp", type=Path)
    p.add_argument("--jobs", type=int, default=8)
    args = p.parse_args()
    args.exe = args.exe.resolve()
    if not (new_run_target(args.out) and args.exe.is_file() and args.jobs > 0):
        p.error("请指定 run 下的新目录、程序和正并发数")
    tasks = select(args.source, args.hardware)
    if not tasks:
        p.error("无倾角终止局")
    args.out.mkdir(parents=True)
    with ThreadPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(lambda j: trial(args, j), itertools.product(tasks, PROBES)))
    with (args.out/"cases.csv").open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    result = report(rows)
    (args.out/"summary.json").write_text(json.dumps(result, indent=2)+"\n")
    print({k: (r["count"], r["finished_under_35"], r["passed"]) for k, r in result.items()})


if __name__ == "__main__":
    main()
