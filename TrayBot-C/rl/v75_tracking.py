"""Replay the frozen fast M3 trials. Timing is measured offline and never used by the policy."""

import json
import sys
from pathlib import Path

import numpy as np
from e6 import ROOT, check, read, write
from e6_special import fixtures
from v74 import M, WORLD, base_reward, engine, wide_reward


def lag_ms(goal, measured, hz):
    # Same interval of measured data for all lags. This includes servo dynamics.
    skip = 150 * (hz // 1000)
    if len(goal) <= skip or np.ptp(goal) < 1e-5:
        return None
    error = [
        np.mean(abs(measured[skip:] - goal[skip - i : len(goal) - i])) for i in range(skip + 1)
    ]
    return np.argmin(error) * 1000 / hz


def tail_cost(distance_mm, hz):
    # Re-score complete and partial action intervals from the physics trace.
    starts = np.arange(0, len(distance_mm), hz // 50)
    length = np.diff(np.r_[starts, len(distance_mm)])
    b = np.zeros((1, len(starts), M + 28))
    b[..., M] = length / hz
    b[..., M + 2] = np.add.reduceat((distance_mm / 1000) ** 2, starts) / length
    return (base_reward(b) - wide_reward(b)).sum()


def sections(x, hz, arm):
    for start, stop, name, axis in [(2, 6, "launch", 0), (6, 9, "turn", 1), (11, 16, "stop", 0)]:
        t = x[start * hz : stop * hz]
        if not len(t):
            continue
        actual, target = t[:, 6 + axis], t[:, 20 + axis]
        err = np.degrees(abs(target - actual))
        world = t[:, 36 + axis]
        idx = np.argmax(t[:, 8])
        yield dict(
            section=name,
            seconds=len(t) / hz,
            joint_mae_deg=err.mean(),
            joint_p99_deg=np.percentile(err, 99),
            joint_max_deg=err.max(),
            joint_lag_ms=lag_ms(target, actual, hz),
            world_mae_deg=np.degrees(abs(t[:, 32 + axis] - world)).mean() if arm in (75, 751) else None,
            world_lag_ms=lag_ms(t[:, 32 + axis], world, hz) if arm in (75, 751) else None,
            angle_clip=np.mean(abs(target) >= np.float32(0.48)),
            saturation=t[:, 46 + axis].mean(),
            torque_peak=abs(t[:, 42 + axis]).max(),
            over35_s=np.count_nonzero(t[:, 8] > 35) / hz,
            wide_cost=tail_cost(t[:, 8], hz),
            peak_mm=t[idx, 8],
            peak_s=start + (idx + 1) / hz,
            ball_mm=t[idx, 38 + axis] * 1000,
            v250_mm_s=t[hz // 4 - 1, 40 + axis] * 1000 if len(t) >= hz // 4 else None,
        )


def run(src, out):
    rows = []
    cases = [c for c in fixtures() if c["id"].startswith("M3/") and c["spec"]["speed"] == 3]
    check(len(cases) == 10, "fast M3")
    pair = [(74, 3, ROOT / "reference/rl-v74/stage2"), (75, WORLD, src)]
    if json.loads((src / "config.json").read_text()).get("calibrated"):
        pair = [(75, WORLD, ROOT / "reference/rl-v75/stage2"), (751, WORLD, src)]
    for arm, flags, root in pair:
        w = np.load(root / "actor.npy")
        scores = {(r["id"], r["half"]): r for r in read(root / "scores.tsv")}
        for half in [False, True]:
            hz = 1000 * (1 + half)
            results, data = engine(flags)(
                [dict(c["spec"], half=half, servo_trace=True) for c in cases], w
            )
            for c, m, trace in zip(cases, results, data, strict=True):
                expected = scores[c["id"], str(half)]
                check(
                    m["valid"]
                    and m["end"] == expected["end"]
                    and m["ball_peak_mm"] == float(expected["peak"]),
                    c,
                )
                x = trace[: m["counts"]["physics"]].astype(float)
                for record in sections(x, hz, arm):
                    rows.append(dict(arm=arm, id=c["id"], half=half, **record))
    write(out, rows)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
