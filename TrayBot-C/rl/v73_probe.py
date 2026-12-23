"""Frozen approach followed by open-loop 50 Hz increments. No policy fitting."""

import sys
from pathlib import Path

import numpy as np
from e6 import check, write
from v7 import ROOT, init
from v72 import MODE, M
from v73 import FLOOR, START, Actor, evaluate, lanes, pool


def scan(out):
    out.mkdir()
    seed = 370000000
    init(seed)
    w = np.load(ROOT / "reference/rl-v71/stage2/actor.npy")
    table = []
    for speed in (0, 1.2, 3.0):
        start = 5800 if speed else 200
        for mode in MODE:
            # A single full pulse, continuous differential inputs and combined demands.
            actions = [(c, 0.0, 20) for c in (0.0, -2.0, 2.0)]
            actions += [(0.0, d, 200) for d in (-0.36, -0.18, 0.18, 0.36)]
            actions += [(c, d, 20) for c in (-1.0, 1.0) for d in (-1.0, 1.0)]
            actions += [(0.0, d, 20) for d in (-2.0, 2.0)]
            specs = [
                {
                    "seed": 0,
                    "kind": "flat",
                    "speed": speed or 1.2,
                    "mode": mode,
                    "height": 830,
                    "test": "M3" if speed else "stand",
                    "ms": start + 200,
                    "probe_ms": start,
                    "common": c,
                    "diff": d,
                    "pulse_ms": t,
                }
                for c, d, t in actions
            ]
            rows, data = evaluate(specs, w if speed else np.zeros_like(w), True)
            for (c, d, t), r, x in zip(actions, rows, data, strict=True):
                z = x[start : r["counts"]["physics"]]
                check(len(z) >= 20, r)
                np.testing.assert_array_equal(z[:20, 18:20], np.broadcast_to(z[0, 18:20], (20, 2)))
                pre = x[start - 1]
                expect = np.clip(
                    z[0, 29:31] + 12 * np.tanh(0.5 * c) + np.array([-1, 1]) * 12 * np.tanh(0.5 * d), -42, 42
                )
                np.testing.assert_allclose(z[0, 18:20], expect, atol=5e-5)
                if abs(c) == 2 or abs(d) == 2:
                    np.testing.assert_allclose(z[0, 22:24], np.clip(expect - z[0, 29:31], -8, 8), atol=1e-4)
                table.append(
                    {
                        "mode": mode,
                        "entry": pre[0],
                        "pulse_ms": t,
                        "c": c,
                        "d": d,
                        "left": z[0, 22],
                        "right": z[0, 23],
                        "c20": z[:20, 22:24].mean(),
                        "d20": (z[:20, 23] - z[:20, 22]).mean() / 2,
                        "v20": z[19, 0],
                        "pitch20": np.rad2deg(z[19, 5]),
                        "yaw20": z[19, 1],
                        "yaw_end": z[-1, 1],
                        "v_end": z[-1, 0],
                        "ms": len(z),
                        "end": r["end"],
                        "ball_peak": z[:, 8].max(),
                        "max_tilt": z[:, 2].max(),
                    }
                )
    write(out / "probe.tsv", table)
    rng = np.random.default_rng(seed)
    a = Actor()
    noise = rng.standard_normal((24, 1024, 4), dtype="f")
    rows = []
    for std in [
        FLOOR,
        (0.12, 0.18, 0.03, 0.03),
        (0.16, 0.24, 0.04, 0.04),
        START,
        (0.21, 0.36, 0.04, 0.04),
        (0.25, 0.42, 0.06, 0.06),
    ]:
        b = pool(lanes(1, seed)).rollout(a.export(), noise * np.array(std, "f"), 1, 0.25, 800, False)
        m = b[..., M:]
        ends = (m[..., 1] > 0).sum()
        rows.append(
            {
                "common": std[0],
                "diff": std[1],
                "pitch": std[2],
                "roll": std[3],
                "sat": m[..., 11].mean(),
                "ends": ends,
                "mean_s": m[..., 0].sum() / max(1, ends),
                "yaw_rms": np.sqrt(np.mean(b[..., 3] ** 2)),
                "ball_rms": np.sqrt(m[..., 2].mean()) * 1000,
                "mean_slew": m[..., 8].mean(),
            }
        )
    write(out / "noise.tsv", rows)
    print("calibration", len(table), len(rows))


if __name__ == "__main__":
    scan(Path(sys.argv[1]))
