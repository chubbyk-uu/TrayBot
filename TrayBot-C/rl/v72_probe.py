"""不训练的复位、差动响应和联合饱和体检。进段后不再读取基线控制器。"""

import sys
from pathlib import Path

import numpy as np
from e6 import write
from v7 import init
from v72 import FLOOR, MODE, ROOT, START, Actor, M, evaluate, lanes, pool


def scan(out):
    out.mkdir()
    init(320000000)
    policy = Actor()
    zeros = np.zeros_like(policy.export())
    reset = []
    for half in [False, True]:
        spec = {"seed": 0, "kind": "flat", "test": "stand", "ms": 100, "speed": 1.2, "half": half}
        _, data = evaluate([spec], zeros)
        for i, x in enumerate(data[0]):
            reset.append(
                {
                    "half": half,
                    "ms": i / (1 + half),
                    "az": x[11],
                    "left": x[14],
                    "right": x[15],
                    "valid": x[27],
                }
            )
    write(out / "reset.tsv", reset)
    # No old policy parameters enter V7.2. Use the archived car only to reach rolling initial states.
    w = np.load(ROOT / "reference/rl-v71/stage2/actor.npy")
    results = []
    for speed in [0, 1.2, 3.0]:
        start = 5800 if speed else 200
        for mode in MODE:
            for common in (0.0, 0.12):
                specs = [
                    {
                        "seed": 0,
                        "kind": "flat",
                        "speed": speed or 1.2,
                        "mode": mode,
                        "test": "M3" if speed else "stand",
                        "height": 830,
                        "ms": start + 200,
                        "probe_ms": start,
                        "common": common,
                        "diff": d,
                    }
                    for d in [0.0, 0.015, 0.03, 0.06, 0.10, 0.12, 0.15, 0.20, 0.24, 0.30, -0.12]
                ]
                rows, data = evaluate(specs, w if speed else np.zeros_like(w), True)
                for spec, r, x in zip(specs, rows, data, strict=True):
                    n = r["counts"]["physics"]
                    assert n > start
                    y = x[start:n]
                    results.append(
                        {
                            "mode": mode,
                            "speed": speed,
                            "initial": x[start - 1, 0],
                            "common": common,
                            "diff": spec["diff"],
                            "yaw100": y[min(len(y), 100) - 1, 1],
                            "yaw_end": y[-1, 1],
                            "torque": ((y[:, 23] - y[:, 22]) * 0.5).mean(),
                            "peak": y[:, 8].max(),
                            "tilt": y[:, 2].max(),
                            "sat": y[:, 24].mean(),
                            "ms": len(y),
                            "end": r["end"],
                        }
                    )
    write(out / "probe.tsv", results)
    rng = np.random.default_rng(320000000)
    noise = rng.standard_normal((24, 512, 4), dtype="f")
    table = []
    for std in [FLOOR, (0.06, 0.10, 0.03, 0.03), START, (0.08, 0.15, 0.04, 0.04), (0.10, 0.20, 0.06, 0.06)]:
        b = pool(lanes(1, 320000000)).rollout(
            policy.export(), noise * np.array(std, "f"), 1, 0.25, 800, False
        )
        m = b[..., M:]
        table.append(
            {
                "common": std[0],
                "diff": std[1],
                "gimbal": std[2],
                "sat": m[..., 11].mean(),
                "ends": (m[..., 1] > 0).sum(),
                "mean_s": m[..., 0].sum() / (m[..., 1] > 0).sum(),
                "yaw_rms": np.sqrt(np.mean(b[..., 3] ** 2)),
                "ball_rms": np.sqrt(m[..., 2].mean()) * 1000,
            }
        )
    write(out / "noise.tsv", table)
    print("reset and differential response", len(reset), len(results), len(table))


if __name__ == "__main__":
    scan(Path(sys.argv[1]))
