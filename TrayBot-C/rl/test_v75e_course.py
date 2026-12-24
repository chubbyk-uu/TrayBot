"""Verify lane counts, actual pushes, wheel unloading and sport exposure before training."""

import sys
from pathlib import Path

import numpy as np
from e6 import write
from v7 import init
from v74 import Grid
from v75d_course import HORIZON, LANES, PERIOD, ROADS, Sampler
from v75e import WIDTH, model
from v75e_course import BUDGET, SEED, monitor, recovery
from v75e_train import original


def audit(out):
    init(SEED)
    w = model("cpu").actor.export()
    for j in range((BUDGET + PERIOD - 1) // PERIOD):
        plan = recovery(j)
        assert len(plan) == LANES
        assert [c["seed"] for c in plan] == list(
            range(
                SEED + j * PERIOD * HORIZON * LANES,
                SEED + j * PERIOD * HORIZON * LANES + LANES,
            )
        )
        assert sum(c.get("vary_push", False) for c in plan) == 8
        assert sum(c.get("sport", False) for c in plan) == 4
        assert sum(c.get("task") == 3 for c in plan) == ROADS
        assert len({(c["height"], c["mode"]) for c in plan[ROADS:]}) == 10
    rows = []
    for bank in [4, 12]:
        for label, fn in [("pilot", original), ("recovery", recovery)]:
            plan = fn(bank)
            z = np.zeros((LANES, 800, 4), dtype="f")
            b = Sampler(plan).sample(w, z, Grid())
            m = b[..., -28:]
            assert np.isfinite(b).all()
            sport = m[ROADS:, :, 21] == 3
            pushes = np.linalg.norm(b[:ROADS, :, WIDTH + 17 : WIDTH + 19], axis=2) > 0
            forward = abs(b[:ROADS, :, WIDTH + 17]) > 0
            onset = pushes & ~np.pad(pushes[:, :-1], ((0, 0), (1, 0)))
            times = (m[:ROADS, :, 26][onset] - 1) * 0.02
            local = [
                i for i, c in enumerate(plan) if c["kind"] in ("step", "groove", "pit")
            ]
            # Actual normal forces from the Critic slice, only for diagnostics.
            normal = b[local, :, WIDTH + 9 : WIDTH + 11]
            unloaded = (normal <= 0).any(2) & (m[local, :, 26] > 100)
            stats = monitor(plan, b)
            assert (
                stats["unloaded"] == unloaded.sum()
                and stats["push_ticks"] == forward.sum()
            )
            if label == "recovery":
                assert sport.sum() >= 3200 and len(times) >= 6 and np.ptp(times) > 0.1
                assert times.min() >= 4.4 and times.max() <= 6.62
                assert unloaded.any()
            rows.append(
                {
                    "mix": label,
                    "bank": bank,
                    "steps": len(b) * 800,
                    "sport_steps": sport.sum(),
                    "pushes": len(times),
                    "forward_ticks": forward.sum(),
                    "first_s": times.min(),
                    "last_s": times.max(),
                    "unloaded_steps": unloaded.sum(),
                    "rim_sport": (sport & (m[ROADS:, :, 1] == 4)).sum(),
                }
            )
    write(out, rows)


if __name__ == "__main__":
    audit(Path(sys.argv[1]))
