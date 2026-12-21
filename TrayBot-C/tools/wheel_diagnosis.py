"""复跑 D250 未过的工况，区分速度偏差方向，检查首项失分前的接地与限幅。"""
import argparse
import csv
import hashlib
import json
import shlex
import subprocess
import tempfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from itertools import repeat

import numpy as np

from hardware_study import ROOT, manifest
from run_paths import new_run_target
from torque_report import read


COLUMNS = ("t_us end_us forward wheel_touch_L wheel_touch_R req_L req_R lim_L lim_R "
           "req_P req_T lim_P lim_T pitch roll pivot_a ball_x ball_y yaw lean rate_L rate_R "
           "est_air_L est_air_R residual_valid slip_L slip_R normal_L normal_R "
           "estimate_v B_gy B_gx estimate_pitch desired_pitch demand_v").split()


def diagnose(path, row, save):
    with path.open() as f:
        header = f.readline().strip().split(",")
        x = np.loadtxt(f, delimiter=",", usecols=[header.index(k) for k in COLUMNS])
    t, end, v, left, right = x.T[:5]
    pitch, roll, pivot, bx, by = x.T[13:18]
    if (len(x) != int(row["log_frames"]) or not np.isfinite(x).all()
            or not np.all(t == np.arange(len(t))*end[0]) or not np.all(end == t+end[0])):
        raise ValueError("逐帧时钟或记录异常")
    # 与评分器相同，状态取步首，积分窗口左闭右开。提前终止局只累计存活片段。
    speed = (t >= 4500000) & (t < 5800000)
    dv = (np.r_[0., v[:-1]] - float(row["target_mps"]))[speed]
    if len(dv) and not np.isclose(abs(dv).mean(), float(row["speed_mae"]), atol=1e-9, rtol=0):
        raise ValueError("未能复现速度误差 " + row["id"])
    first = round(float(row["first_violation_s"])*1e6)
    span = (end > first-150000) & (end <= first)
    wheel = (abs(x[:, 5:7] - x[:, 7:9]) > 1e-8).any(axis=1)
    tray = (abs(x[:, 9:11] - x[:, 11:13]) > 1e-8).any(axis=1)
    ms = end[0]/1000
    # 保留速度评分窗口及首项失分前后半秒，提前终止则保留到末帧。
    keep = (t >= min(4200000, first-500000)) & (t < max(5800000, first+500000))
    np.savez_compressed(save, fields=COLUMNS, samples=x[keep])
    return dict(id=row["id"], end=row["end"], issues=row["issues"], first=row["first_violation"],
                first_s=first/1e6, kind=row["kind"], side=row["side"], mps=row["target_mps"],
                height_m=row["amplitude_m"], grade_deg=row["grade_deg"],
                deficit_m=np.maximum(-dv, 0).sum()*ms/1000, excess_m=np.maximum(dv, 0).sum()*ms/1000,
                clipped_error_m=np.abs(dv[wheel[speed]]).sum()*ms/1000,
                unloaded_error_m=np.abs(dv[(left+right)[speed] < 2]).sum()*ms/1000,
                single_ms=np.sum(span & (left+right == 1))*ms, flight_ms=np.sum(span & (left+right == 0))*ms,
                wheel_clip_ms=np.sum(span & wheel)*ms, gimbal_clip_ms=np.sum(span & tray)*ms,
                pivot_peak_mps2=pivot[span].max(), ball_peak_mm=np.hypot(bx[span], by[span]).max()*1000,
                final_pitch_deg=np.degrees(pitch[-1]), final_roll_deg=np.degrees(roll[-1]))


def summarize(rows):
    speed = [r for r in rows if r["issues"] == "speed_mae"]
    tilt = [r for r in rows if r["end"] == "tilt"]
    def count(items, predicate):
        return sum(1 for r in items if predicate(r))

    return dict(first=Counter(r["first"] for r in rows), end=Counter(r["end"] for r in rows),
                speed_only=dict(count=len(speed),
                                slower=count(speed, lambda r: r["deficit_m"] > r["excess_m"]),
                                **{key: sum(r[key] for r in speed) for key in
                                   ("deficit_m", "excess_m", "clipped_error_m", "unloaded_error_m")}),
                tilt=dict(count=len(tilt), clip=count(tilt, lambda r: r["wheel_clip_ms"] > 0),
                          flight=count(tilt, lambda r: r["flight_ms"] > 0),
                          roll_dominant=count(tilt, lambda r: abs(r["final_roll_deg"]) >
                                              abs(r["final_pitch_deg"]))))


def trial(args, row):
    with tempfile.TemporaryDirectory(dir=args.tmp) as tmp:
        folder = Path(tmp) / "trial"
        cmd = [args.exe, *shlex.split(row["cmd"]), "--out", folder]
        run = subprocess.run(cmd, cwd=ROOT)
        if run.returncode != 1:
            raise ValueError("未复现预期失败 " + row["id"])
        m = json.loads((folder / "metrics.json").read_bytes())
        if (not m["valid"] or m["pass"] or m["log_drops"] or m["end"] != row["end"] or
                m["first_violation"] != row["first_violation"] or
                m["first_violation_s"] != float(row["first_violation_s"]) or
                hashlib.sha256((folder / "replay.bin").read_bytes()).hexdigest() != row["replay_sha256"]):
            raise ValueError("与冻结结果不同 " + row["id"])
        return diagnose(folder / "telemetry.csv", row, args.out / (row["id"].replace("/", "_")+".npz"))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--baseline", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    p.add_argument("--tmp", type=Path)
    p.add_argument("--jobs", type=int, default=8)
    args = p.parse_args()
    rows, digest = read(args.baseline, 8, manifest())
    if digest != json.loads((ROOT / "reference/d250-torque-v2.json").read_bytes())["evidence"]["8"]:
        p.error("需要第 2 版传感器的 D250 八牛米基线")
    if not new_run_target(args.out) or args.jobs < 1:
        p.error("需要 run 下的新目录和正数并发量")
    failures = [r for r in rows.values() if not r["pass"]]
    args.out.mkdir(parents=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        results = list(pool.map(trial, repeat(args), failures))
    with (args.out / "failures.csv").open("x", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
    stats = summarize(results)
    (args.out / "summary.json").write_text(json.dumps(stats, indent=2) + "\n")
    print(stats)


if __name__ == "__main__":
    main()
