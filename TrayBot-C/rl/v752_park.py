"""冷启动驻车，核对评分后按时间分开看位置偏移与云台摆动。"""

import sys
from pathlib import Path

import numpy as np
from e6 import REF, check, read, write
from v74 import WORLD, engine


def analyze(src, out):
    rows = []
    for arm, path in [
        ("old", REF / "rl-v751/stage2"),
        ("raw", src / "raw"),
        ("ema", src / "stage2"),
    ]:
        w = np.load(path / "actor.npy")
        for ref in read(path / "park.tsv"):
            half = ref["half"] == "True"
            hz = 2000 if half else 1000
            plan = [
                {
                    "kind": "flat",
                    "test": "stand",
                    "seed": 150000000,
                    "speed": 1.2,
                    "half": half,
                    "ms": 128000,
                    "servo_trace": True,
                }
            ]
            reports, data = engine(WORLD)(plan, w)
            x = data[0]
            check(
                reports[0]["end"] == "time"
                and reports[0]["ball_rms_mm"] == float(ref["rms"]),
                arm,
            )
            lock = np.flatnonzero(x[:, 16])[0]
            check(lock == round(hz * float(ref["lock_s"])), ref)
            for start, end in [
                (0, lock),
                (lock, hz),
                (hz, 5 * hz),
                (5 * hz, 10 * hz),
                (10 * hz, 32 * hz),
                (32 * hz, 64 * hz),
                (64 * hz, 104 * hz),
                (104 * hz, 128 * hz),
            ]:
                f = x[start:end].astype(float)
                bp, gp, gr, req, world = np.rad2deg(f[:, [5, 6, 7, 32, 36]].std(axis=0))
                rows.append(
                    {
                        "arm": arm,
                        "half": half,
                        "start_s": start / hz,
                        "end_s": end / hz,
                        "x_mm": 1000 * f[-1, 3],
                        "local_mm": 1000 * f[-1, 17],
                        "span_mm": 1000 * np.ptp(f[:, 3]),
                        "mean_mm": 1000 * f[:, 3].mean(),
                        "body_deg": bp,
                        "pitch_deg": gp,
                        "roll_deg": gr,
                        "requested_world_deg": req,
                        "world_deg": world,
                        "ball_rms_mm": np.sqrt(np.mean(f[:, 8] ** 2)),
                    }
                )
    write(out, rows)


if __name__ == "__main__":
    analyze(*map(Path, sys.argv[1:]))
