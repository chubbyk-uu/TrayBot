"""把保存的 MPC 预测按源时刻与稍后得到的真值对齐，不接入仿真控制。"""

import csv
import json
import sys
from pathlib import Path

import numpy as np
from traces import open_trace


def prediction(root):
    with (root / "mpc.csv").open() as f:
        data = [r for r in csv.DictReader(f) if r["status"] == "solved"]
    cols = ["end_us", "forward", "yaw", "pitch", "q_pitch", "q_roll", "ball_x", "ball_y"]
    f = root / "telemetry.csv"
    with open_trace(f) as stream:
        fields = stream.readline().decode().strip().split(",")
        a = np.loadtxt(stream, delimiter=",", usecols=[fields.index(c) for c in cols], ndmin=2)
    result = {}
    for h in [10, 400]:
        stamps = np.array([int(r["source_us"]) + h * 1000 for r in data])
        i = np.searchsorted(a[:, 0], stamps)
        valid = i < len(a)
        names = ["v", "w", "pitch", "qp", "qr", "bx", "by"]
        pred = np.array([[float(r[f"{c}_{h}"]) for c in names] for r in data])
        err = pred[valid] - a[i[valid], 1:]
        rms = (err**2).mean(axis=0) ** 0.5
        result[h] = {
            "count": len(err),
            "rms_SI": dict(zip(names, rms)),
            "ball_mm": float(np.hypot(*rms[-2:]) * 1000),
        }
    (root / "prediction.json").write_text(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    for d in sys.argv[1:]:
        result = prediction(Path(d))
        print(d, " ".join(f"{k} ms {r['ball_mm']:.3f} mm" for k, r in result.items()))
