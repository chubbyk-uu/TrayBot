"""Training mix for E3. Seeds are disjoint from the pilot and development plan."""

import numpy as np
from v75d_course import HORIZON, LANES, PERIOD, ROADS, specs
from v75e import FEATURES, WIDTH

SEED = 680000000
BUDGET = 2500


def recovery(bank):
    start = SEED + bank * LANES * HORIZON * PERIOD
    rng = np.random.default_rng(start + 200000)
    plan = specs(bank, SEED)
    level = min(1.0, 0.5 + 0.5 * bank / 10)
    # 16 local obstacles, ten slopes/rough/route, eight pushes and two payload lanes.
    local = [c for c in plan[:ROADS] if c["kind"] in ("step", "groove", "pit")]
    # Keep two full routes with payload and two isolated payload controls.
    other = []
    for kind, count in (("flat", 4), ("uphill", 1), ("downhill", 1), ("route", 2)):
        candidates = [c for c in plan[:ROADS] if c["kind"] == kind]
        if kind == "flat":
            candidates.sort(key=lambda c: "payload_kg" in c.get("challenge", {}))
        other.extend(candidates[:count])
    assert len(local) == 16
    for i, c in enumerate(local):
        c["speed"] = float(
            rng.uniform(1.4, 3.0) if i % 4 == 0 else rng.uniform(2.35, 3.0)
        )
        c["start"] = c["speed"] * rng.uniform(1.55, 2.5)
        if c["kind"] != "pit" and i % 4:
            c["sharp"] = True
            c["side"] = rng.choice(["left", "right"])
        if i % 4:
            c["truncate_steps"] = 425
        else:
            c.pop("truncate_steps", None)
    assert len(other) == 8
    for i, c in enumerate(other):
        axis = "y" if i >= 6 else "x"
        amp = (1 if i % 2 else -1) * rng.uniform(1.5, 5.0) * level
        c.update(
            kind="flat",
            challenge={f"push_{axis}_Ns": amp},
            speed=rng.uniform(1.25, 3.0),
            vary_push=True,
        )
        for k in ["mm", "grade", "length"]:
            c.pop(k, None)
        if i not in (1, 4):
            c["truncate_steps"] = 425
    # Dedicated sport lanes supplement the rotating lanes on all ten geometries.
    for i, c in enumerate(plan[ROADS:]):
        if (i + bank) % 12 < 4:
            c.update(task=2, rotate=False, sport=True)
    return [dict(c, features=FEATURES) for c in plan]


def monitor(plan, b):
    # Ground truth is read offline, after the policy update.
    z = b[..., -28:]
    m = b[:ROADS, :, WIDTH : WIDTH + 36]
    pushed = np.abs(m[..., 17]) > 0
    since = -m[..., 16]
    recovering = (m[..., 14] != 0) & (since >= 0.2) & (since < 0.8)
    local = np.array([c["kind"] in ("step", "groove", "pit") for c in plan[:ROADS]])
    unloaded = (m[..., 9:11] <= 0).any(2) & (z[:ROADS, :, 26] > 100) & local[:, None]
    sport = z[ROADS:, :, 21] == 3
    return {
        "push_ticks": pushed.sum(),
        "recovery_ticks": recovering.sum(),
        "recovery_abs_sum": z[:ROADS, :, 5][recovering].sum(),
        "unloaded": unloaded.sum(),
        "sport_rim": (sport & (z[ROADS:, :, 1] == 4)).sum(),
    }
