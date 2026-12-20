"""用相同单障碍比较两轴转矩响应时间。保留全部失败和覆盖信息。"""
import argparse
import csv
import itertools
import json
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from reproduce import ROOT


def trial(case, args):
    lane, speed, relief, lag = case
    with tempfile.TemporaryDirectory(dir=args.tmp) as temp:
        folder = Path(temp) / "trial"
        result = subprocess.run([
            args.exe, "road", "--hardware", args.hardware, "--controller", "mpc21", "--terrain", lane,
            "--side", "left", "--relief-mm", str(relief), "--target-mps", str(speed),
            "--dt-ms", str(args.dt), "--gimbal-tau-ms", str(lag), "--out", folder,
        ], cwd=ROOT)
        m = json.loads((folder / "metrics.json").read_bytes())
        if not m["valid"] or result.returncode != int(not m["pass"]) or m["log_drops"]:
            raise RuntimeError(f"记录无效 {case}")
        with (folder / "telemetry.csv").open() as stream:
            header = stream.readline().strip().split(",")
            fields = "desired_qp desired_qr q_pitch q_roll req_P req_T lim_P lim_T tau_P tau_T"
            columns = [header.index(name) for name in fields.split()]
            data = np.loadtxt(stream, delimiter=",", usecols=columns, ndmin=2)
        road = m["road"]
        return dict(
            lane=lane, speed=speed, relief_mm=relief, tau_ms=lag, dt_ms=args.dt,
            end=m["end"], passed=m["pass"], covered=road["covered"], on_target=road["on_target"],
            entry_mps=road["entry_mps"], rms_mm=m["ball_rms_mm"], peak_mm=m["ball_peak_mm"],
            angle_error_deg=np.rad2deg(np.max(np.abs(data[:, :2] - data[:, 2:4]))),
            clipped_ms=args.dt * np.any(np.abs(data[:, 4:6] - data[:, 6:8]) > 1e-8, axis=1).sum(),
            torque_Nm=np.max(np.abs(data[:, 8:10])), replay_sha256=m["replay_sha256"],
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    parser.add_argument("--hardware", choices=("base", "d220", "d250", "d280"), default="d250")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--tmp", type=Path)
    parser.add_argument("--dt", type=float, choices=[1, .5], default=1.)
    args = parser.parse_args()
    args.exe = args.exe.resolve()
    args.out = args.out.resolve()
    if (ROOT / "run").resolve() not in args.out.parents or args.out.exists():
        parser.error("请指定工程 run 下未使用的输出目录")
    args.out.mkdir(parents=True)
    cases = itertools.product(["step", "groove"], [1.2, 1.9], [10, 15], [0, 2, 5, 10, 20])
    with ThreadPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(lambda case: trial(case, args), cases))
    with (args.out / "gimbal.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print("通过", sum(r["passed"] for r in rows), "/", len(rows))


if __name__ == "__main__":
    main()
