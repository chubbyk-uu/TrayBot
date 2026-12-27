"""V8 底盘配对课程。只从训练随机流生成，不读取任何验收清单。"""

import random

from v76joint_course import obstacle
from v76pure_course import example

SEED = 2_014_000_000
BASE = 2_014_100_000
QUOTA = dict(park=10, script=8, manual=6, slope=10, edge=10, disturbance=4)
LANES, HORIZON, BANK, TOTAL = sum(QUOTA.values()), 128, 50, 9750
CHECKS = sorted({*range(500, TOTAL, 500), 950, 1550, 1850, TOTAL})


def schedule(batch):
    if not 1 <= batch <= TOTAL:
        raise ValueError("batch outside training budget")
    bank = (batch - 1) // BANK
    return bank, min(1.0, bank / 30), batch % BANK == 0


def surface(s, group, slot, bank, level, rng):
    # Keep the V7.6 moving tray, side, edge geometry and approach draws.
    variant = slot if slot < 8 else (5 if group == "slope" and slot == 8 else 7)
    obstacle(s, group, variant, bank, level, rng)
    if group == "slope":
        # Two hill stops with opposite grade, three mixed routes, five through runs.
        if slot in (7, 9):
            uphill = (slot == 7) == (bank % 2 == 0)
            v = rng.uniform(0.8, 1.65)
            s.update(
                kind="uphill" if uphill else "downhill",
                speed=v,
                start=rng.uniform(5.85, 6.45) * v,
                length=3.4 * v,
            )
        elif slot == 4 and bank % 2:
            s["kind"] = "downhill"
            s["task"] = "turn_downhill" if s.get("yaw") else "downhill"
        if slot in (0, 1):
            # Include both slower and faster approaches on steep ramps.
            v = rng.uniform(0.72, 1.82)
            s.update(speed=v, start=(1 - level) * 0.48 + level * v * rng.uniform(1.5, 2.8))
        steep = slot in (0, 1, 5) or rng.random() < 0.3
        s["grade"] = 1 + level * (rng.uniform(12, 20) - 1 if steep else rng.uniform(1, 11))
        if s["kind"] == "route":
            s["mm"] = rng.uniform(2, 4 + 16 * level)
    else:
        if slot in (7, 8):
            if (slot == 7) == (bank % 2 == 0):
                s.update(kind="wave", length=rng.uniform(1.0, 2.0), mm=rng.uniform(3, 6 + 44 * level))
            else:
                s.update(kind="rough", length=rng.uniform(4, 6), mm=rng.uniform(2, 4 + 16 * level))
            s["task"] = ("turn_" if s.get("yaw") else "") + s["kind"]
        elif slot == 9:
            # Extra sided impacts. 'obstacle' slot 7 generated a through-run.
            kind = ("step", "groove", "pit")[bank % 3]
            s.update(
                kind=kind,
                task=("turn_" if s.get("yaw") else "") + kind,
                side=rng.choice(["left", "right"]),
                sharp=kind != "pit",
                length=rng.uniform(0.2, 0.42),
                mm=rng.uniform(3, 5 + (20 if kind == "step" else 45) * level),
            )
        if s["kind"] == "groove":
            s["length"] = rng.uniform(0.10, 0.15 + 0.25 * level)


def plan(bank, *, smoke=False, seed_base=BASE):
    if not 0 <= bank < TOTAL // BANK:
        raise ValueError("course index")
    level = schedule(bank * BANK + 1)[1]
    base = seed_base + int(smoke) * 100_000 + bank * LANES
    specs = []
    for group, count in QUOTA.items():
        for j in range(count):
            seed = base + len(specs)
            rng = random.Random(seed + 1_000_000)
            k = count * bank + j
            design = (3 * j + 7 * bank + bank // 10) % 10
            source = "single" if group in ("slope", "edge") else group
            if group == "manual" and j == 5 and bank % 3 == 2:
                source, k = "arena", bank // 3
            if group == "script":
                if j < 3:
                    k = 8 + (0, 3, 2)[j] + 16 * (bank % 4)
                else:
                    # A rotating set avoids always dropping one maneuver from each speed band.
                    k = 5 * bank + j - 3
            if group == "disturbance":
                k = 6 * bank + (0, 1, 3 if bank % 2 else 4, 1)[j]
            s = example("1b", source, k, design, seed, level)
            s["group"] = group
            if group == "script" and j < 3:
                s["speed"] = rng.uniform(2.8, 3.2) * (0.15 + 0.85 * level)
            if group in ("slope", "edge"):
                surface(s, group, j, bank, level, rng)
            if group == "disturbance":
                if j in (1, 2) and level < 0.3:
                    s["onset_ms"] = round(1000 + level / 0.3 * (s["onset_ms"] - 1000))
                if j == 3:
                    s.pop("push")
                    s.pop("onset_ms")
                    mu = [v + 0.45 * (1 - level) for v in (0.10, 0.20, 0.30, 0.35, 0.45)]
                    shift = bank % len(mu)
                    s["friction"] = mu[shift:] + mu[:shift]
                    s["challenge"]["wheel_mu"] = s["friction"][0]
                    s.update(task="low_grip", speed=rng.uniform(0.8, 1.2 + 1.8 * level))
                    if bank % 2:
                        s.update(
                            kind="rough",
                            start=s["speed"] * rng.uniform(1.6, 2.4),
                            length=rng.uniform(4, 6),
                            mm=rng.uniform(2, 4 + 16 * level),
                        )
            specs.append(s)
    i = len(specs) - 4
    specs[i] = dict(
        specs[i + 1], seed=specs[i]["seed"], push=[0.0, 0.0], task="unforced", pair=specs[i + 1]["seed"]
    )
    random.Random(base).shuffle(specs)
    return specs
