"""从各起点直行并停车，分别报告终止状态、覆盖距离和偏离车道的情况。"""
import argparse
import csv
import json
import os
import struct
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from reproduce import ROOT

LANES = "center slope cross wave mixed grip step groove pit ripple gravel".split()


# Separate fixed open-loop schedules for a longer Sport traversal. No waypoint
# or station information is passed to the controller.
RELEASE_S = dict(cross=40.3, step=43.767, gravel=41.5, groove=43.767, pit=35.6, ripple=37.7)


def hits(path, lane, track):
    """轮心投影到目标横截面中心的最短距离，不能据此推断冲击力。"""
    if lane not in ("pit", "step", "groove"):
        return None
    with (path / "telemetry.csv").open() as src:
        header = src.readline().strip().split(",")
        columns = [header.index("wheel_" + wheel + "_" + axis)
                   for wheel in ("L", "R") for axis in ("x", "y")]
        data = np.loadtxt(src, delimiter=",", usecols=columns, ndmin=2)
    y0 = (data[0, 1] + data[0, 3]) * .5
    count = 0
    for x in range(-20, 21, 10):
        for i in (-1, 0, 1):
            # First target spans both wheels on step and groove lanes.
            if lane != "pit" and i == -1:
                ok = all(np.any((np.abs(data[:, j] - (x-2)) <= .1) &
                                (np.abs(data[:, j+1] - y0) <= 1.)) for j in (0, 2))
            else:
                left = (i != 0) if lane == "pit" else (i == 0)
                j = 0 if left else 2
                y = y0 + (.5 if left else -.5) * track
                ok = np.hypot(data[:, j] - (x+2*i), data[:, j+1] - y).min() <= .10
            count += int(ok)
    return count


def run(lane, args):
    # Center has only half the remaining distance to the map boundary.
    distance = 24 if lane == "center" else 52
    stop = 1 + distance / args.speed
    if args.traverse:
        stop = RELEASE_S.get(lane, stop)
    folder = args.out / lane
    folder.mkdir()
    (folder / "inputs.csv").write_text(
        "t_us,wall_us,action,forward,yaw,rate\n"
        f"1000000,1000000,0,{args.speed},0,0\n"
        f"{round(1000*stop)*1000},0,0,0,0,0\n"
    )
    with tempfile.TemporaryDirectory(dir=args.tmp) as temp:
        target = Path(temp) / "trial"
        command = [
            args.exe, "drive", "--hardware", args.hardware, "--controller", args.controller, "--headless",
            "--terrain", "arena", "--spawn", lane, "--seed", str(args.seed),
            "--dt-ms", str(args.dt),
            "--drive-profile", args.profile, "--inputs", folder, "--duration-s",
            str(round(1000*stop)/1000+5), "--out", target,
        ]
        if args.impact_guard or args.traverse:
            command.append("--impact-guard")
        result = subprocess.run(command, cwd=ROOT)
        m = json.loads((target / "metrics.json").read_bytes())
        if (not m["valid"] or result.returncode != int(not m["pass"]) or m["log_drops"]
                or m["command_drops"] or m["arena"]["spawn"] != lane
                or abs(sum(m["ball_zone_fraction"]) - 1) > 1e-8):
            raise RuntimeError(f"{lane} 记录无效")
        (folder / "metrics.json").write_text(json.dumps(m, indent=2) + "\n")
        data = (target / "replay.bin").read_bytes()
        if data[:8] != b"TBV1REP1" or len(data) != 8 + 568 * m["log_frames"]:
            raise ValueError(f"{lane} 回放格式错误")
        coords = list(struct.iter_unpack("<8x3d536x", memoryview(data)[8:]))
        x0, y0, _ = coords[0]
        # Report elapsed time over the same 44 m span. Never credit short
        # runs that ended before crossing the last obstacle station.
        entry = next((i for i, pt in enumerate(coords) if pt[0] >= -22), None)
        finish = next((i for i, pt in enumerate(coords) if pt[0] >= 22), None)
        mean_speed = (44000 / (args.dt * (finish - entry))
                      if lane != "center" and finish is not None and finish > entry else None)
        return dict(
            spawn=lane, end=m["end"], travel_x_m=coords[-1][0]-x0, mean_x_mps=mean_speed,
            release_s=round(stop, 3), guarded_s=m["guarded_s"], limited_s=m["limited_s"],
            markers_of_15=hits(target, lane, m["arena"]["track"]),
            in_lane=all(abs(y-y0) <= (8 if lane == "center" else 2) for _, y, _ in coords),
            lateral_m=max(abs(y-y0) for _, y, _ in coords),
            axle_z_range_m=max(z for _, _, z in coords)-min(z for _, _, z in coords),
            rms_mm=m["ball_rms_mm"], peak_mm=m["ball_peak_mm"],
            within_10mm=sum(m["ball_zone_fraction"][:2]), stop_mae=m["stop_mae"],
            replay_sha256=m["replay_sha256"],
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    parser.add_argument("--hardware", choices=("base", "d220", "d250", "d280"), default="d250")
    parser.add_argument("--jobs", type=int, default=min(4, os.cpu_count() or 1))
    parser.add_argument("--tmp", type=Path)
    parser.add_argument("--controller", choices=["classical", "mpc", "mpc21"], default="mpc21")
    parser.add_argument("--profile", choices=["standard", "sport"], default="standard")
    parser.add_argument("--speed", type=float, default=1.2)
    parser.add_argument("--spawn", choices=LANES, help="只跑指定车道")
    parser.add_argument("--dt", type=float, choices=[1, .5], default=1.)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--impact-guard", action="store_true", help="启用 Sport 驾驶保护")
    parser.add_argument("--traverse", action="store_true", help="开启驾驶保护并使用延长的直行指令")
    args = parser.parse_args()
    if args.impact_guard and (args.profile != "sport" or args.controller != "mpc21"):
        parser.error("--impact-guard 用于 mpc21 --profile sport")
    if args.traverse and (args.profile != "sport" or args.speed != 1.9 or args.controller != "mpc21"):
        parser.error("--traverse 用于 mpc21 --profile sport --speed 1.9")
    if not .2 <= args.speed <= (1.2 if args.profile == "standard" else 1.9):
        parser.error("车速超出驾驶档位范围")
    args.out = args.out.resolve()
    if (ROOT / "run").resolve() not in args.out.parents or args.out.exists():
        parser.error("请指定工程 run 下未使用的输出目录")
    args.exe = args.exe.resolve()
    if args.tmp:
        args.tmp = args.tmp.resolve()
    args.out.mkdir(parents=True)
    with ThreadPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(lambda lane: run(lane, args), [args.spawn] if args.spawn else LANES))
    with (args.out / "lanes.csv").open("x", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print("行驶至指令结束", sum(row["end"] == "time" for row in rows), "/", len(rows))


if __name__ == "__main__":
    main()
