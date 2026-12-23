"""Frozen response checks only. No replacement of the policy used by the Stage 2 gate."""

import sys
from pathlib import Path

import numpy as np
from e6 import check, read, write
from v74 import engine


def run(folder, out):
    evaluate = engine(3)
    # Reuse the predeclared development turns, plus the 3 m/s development stop.
    tasks = [
        {
            "kind": "flat",
            "height": height,
            "mode": mode,
            "speed": 2.85,
            "maneuver": "turn",
            "yaw": -0.55,
            "seed": 461000000 + 2 * i + j,
        }
        for i, height in enumerate((630, 730, 830, 930, 1030))
        for j, mode in enumerate(("fixed_mass", "linear_density"))
    ]
    tasks.append({"kind": "flat", "speed": 3.0, "maneuver": "brake", "yaw": 0.0, "seed": 390000019})
    rows = []
    for step in (4000, 4500, 4883):
        w = np.load(folder / ("actor.npy" if step == 4883 else f"checkpoint-{step}.npy"))
        ref = next(
            r
            for r in read(folder / "dev.tsv")
            if int(r["batch"]) == step and int(r["seed"]) == 390000019
        )
        scores, data = evaluate(tasks, w)
        check(float(ref["peak"]) == scores[-1]["ball_peak_mm"], ref)
        for case, r, x in zip(tasks, scores, data, strict=True):
            n = r["counts"]["physics"]
            x = x[:n].astype(float)
            k = x[:, 8].argmax()
            turn = x[6999:8499]
            rows.append(
                {
                    "batch": step,
                    **case,
                    "end": r["end"],
                    "passed": r["pass"],
                    "peak": r["ball_peak_mm"],
                    "peak_s": (k + 1) * 0.001,
                    "rms": r["ball_rms_mm"],
                    "mean_yaw": turn[:, 1].mean() if len(turn) else None,
                    "yaw_mae": r["yaw_mae"],
                    "v_mae": r["speed_mae"],
                    "stop": r["stop_mae"],
                    "turn_wheel_sat": turn[:, 24].mean() if len(turn) else None,
                }
            )
    write(out, rows)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
