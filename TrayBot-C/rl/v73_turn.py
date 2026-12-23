"""Frozen straight/turn ablation. Only the yaw command changes. Never used by PPO."""

import sys
from pathlib import Path

import numpy as np
from e6 import check, read, write
from e6_special import fixtures
from v73 import evaluate


def compare(source, out, *, evaluate=evaluate):
    w = np.load(source / "actor.npy")
    plan = [c for c in fixtures() if c["id"].startswith("M3/") and c["spec"]["speed"] == 3]
    scores = {(r["id"], r["half"]): r for r in read(source / "scores.tsv")}
    table = []
    for half in (False, True):
        hz = 1000 * (1 + int(half))
        for cmd in (0.0, 0.3, 0.6):
            cases = [dict(c["spec"], half=half, yaw=cmd, maneuver="turn") for c in plan]
            rows, data = evaluate(cases, w)
            if not cmd:
                before = data[:, : 6 * hz].copy()
            for i, (c, r, x) in enumerate(zip(plan, rows, data, strict=True)):
                np.testing.assert_array_equal(x[: 6 * hz], before[i])
                n = r["counts"]["physics"]
                x = x[:n]
                if cmd == 0.6:
                    score = scores[c["id"], str(half)]
                    check(score["end"] == r["end"] and float(score["peak"]) == r["ball_peak_mm"], c)
                pre = x[: 6 * hz]
                turn = x[6 * hz : 9 * hz]
                cross = np.flatnonzero(x[:, 8] > 100)
                table.append(
                    {
                        "id": c["id"],
                        "half": half,
                        "yaw_cmd": cmd,
                        "end": r["end"],
                        "seconds": r["duration_s"],
                        "initial_peak": pre[:, 8].max(),
                        "after_peak": x[6 * hz :, 8].max(),
                        "speed_mae": r["speed_mae"],
                        "turn_s": len(turn) / hz,
                        "turn_peak": turn[:, 8].max(),
                        "turn_yaw": turn[:, 1].mean(),
                        "turn_speed": turn[:, 0].mean(),
                        "turn_roll_deg": np.rad2deg(abs(turn[:, 7]).max()),
                        "turn_goal_deg": np.rad2deg(abs(turn[:, 21]).max()),
                        "peak_vyaw": abs(turn[:, 0] * turn[:, 1]).max(),
                        "cross_s": (cross[0] + 1) / hz if len(cross) else "NA",
                    }
                )
    write(out, table)


if __name__ == "__main__":
    compare(Path(sys.argv[1]), Path(sys.argv[2]))
