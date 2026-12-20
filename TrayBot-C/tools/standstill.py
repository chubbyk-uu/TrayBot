"""量化理想驱动模型的静止波动。默认 30 秒，取最后 10 秒的全部积分步。"""
import argparse
import csv
import json
import subprocess
import tempfile
from pathlib import Path

import numpy as np

from reproduce import ROOT


def measure(path):
    fields = ["end_us", "pitch", "forward", "ball_x", "ball_y", "tau_L", "tau_R"]
    with (path / "telemetry.csv").open() as src:
        columns = src.readline().strip().split(",")
        a = np.loadtxt(src, delimiter=",", usecols=[columns.index(k) for k in fields])
    t, pitch, forward, x, y, left, right = a[a[:, 0] > 20_000_000].T
    if t[-1] != 30_000_000 or np.any(np.diff(t) != t[1] - t[0]):
        raise ValueError("静止记录不完整")
    return dict(
        pitch_pp_deg=np.rad2deg(np.ptp(pitch)),
        pitch_std_deg=np.rad2deg(np.std(pitch)),
        speed_rms_mm_s=1000 * np.sqrt(np.mean(forward**2)),
        ball_rms_mm=1000 * np.sqrt(np.mean(x*x+y*y)),
        ball_peak_mm=1000 * np.hypot(x, y).max(),
        wheel_pp_Nm=max(np.ptp(left), np.ptp(right)),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    parser.add_argument("--hardware", choices=("base", "d220", "d250", "d280"), default="d250")
    args = parser.parse_args()
    out = args.out.resolve()
    if (ROOT / "run").resolve() not in out.parents or out.exists():
        parser.error("请指定工程 run 下未使用的输出目录")
    out.mkdir(parents=True)
    rows = []
    for name, speed in (("rest", 0), ("stop", 1.2)):
        folder = out / name
        folder.mkdir()
        (folder / "inputs.csv").write_text(
            "t_us,wall_us,action,forward,yaw,rate\n"
            f"2000000,0,0,{speed},0,0\n8000000,0,0,0,0,0\n"
        )
        for version in ("classical", "mpc", "mpc21"):
            for dt in ("1", "0.5"):
                with tempfile.TemporaryDirectory(dir=folder) as tmp:
                    path = Path(tmp) / "trial"
                    subprocess.run([
                        args.exe.resolve(), "drive", "--hardware", args.hardware, "--headless", "--inputs", folder,
                        "--controller", version, "--dt-ms", dt, "--duration-s", "30",
                        "--out", path,
                    ], cwd=ROOT, check=True)
                    m = json.loads((path / "metrics.json").read_bytes())
                    if not m["valid"] or m["log_drops"] or m["end"] != "time":
                        raise ValueError("静止实验无效")
                    rows.append(dict(mode=name, controller=version, dt_ms=dt,
                                     **measure(path), replay_sha256=m["replay_sha256"]))
    with (out / "standstill.csv").open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
