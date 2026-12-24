"""固定球道路课程，12 路平地始终保留。"""

import json

import numpy as np
import v76_native as native
from e6 import REF, ROOT, normalize
from v7_terrain import terrain
from v761_train import M, S, score

BASE = REF / "rl-v76/1a/actor.npy"
SEED = 790000000
BANK = 50
BUDGET = 2000
BATCH = 48 * 128
EXTRA = native.road_extra
OFFSET = M + 17


def course(bank, seed=SEED):
    first = seed + BANK * BATCH * bank
    rng = np.random.default_rng(first)
    u = rng.uniform
    level = min(1.0, 0.7 + bank * 0.03)
    specs = []
    for j in range(2):
        for c in terrain(first + 14 * j, level):
            s = normalize(c)
            if s["kind"] == "flat":
                continue
            if s["kind"] in ("step", "pit", "groove"):
                s["speed"] = u(1.6, 3.0) if j == 0 else u(2.45, 3.0)
                s["start"] = s["speed"] * u(1.6, 2.5)
                if (j + bank) % 2:
                    s["steps"] = 450
            specs.append(s)
    # Two independent low-grip / payload lanes, without displacing slope or route.
    specs.extend(
        [
            {
                "kind": "rough",
                "speed": u(1.2, 2.8),
                "mm": u(6, 18),
                "challenge": {"wheel_mu": 0.1 if bank % 4 == 0 else u(0.18, 0.45)},
            },
            {
                "kind": "flat",
                "speed": u(0.8, 3.0),
                "challenge": {"payload_kg": u(0.1, 4.0)},
            },
        ]
    )
    for i in range(10):
        challenge = {}
        if i < 8:
            axis = "x" if i < 6 else "y"
            challenge[f"push_{axis}_Ns"] = (-1 if i % 2 else 1) * u(1.5, 5.5) * level
        specs.append(
            {
                "kind": "flat",
                "speed": u(1.0, 3.0),
                "challenge": challenge,
                "steps": 450 if i < 6 else 800,
            }
        )
    specs.extend([{"rotate": True} for _ in range(12)])
    for i, s in enumerate(specs):
        k = (bank * 3 + i) % 10
        s.setdefault("height", 630 + 100 * (k // 2))
        s.setdefault("mode", ("fixed_mass", "linear_density")[k % 2])
        s["seed"] = first + i
    assert len(specs) == 48
    return specs


def pool(specs):
    return native.ChassisPool(str(ROOT), specs[0]["seed"], json.dumps(specs))


def states(a):
    return tuple(
        np.concatenate(
            [
                a[..., i * S : (i + 1) * S],
                a[..., OFFSET + i * EXTRA : OFFSET + (i + 1) * EXTRA],
            ],
            axis=-1,
        )
        for i in (0, 1)
    )


def road_score(b):
    # Preserve 1a tracking terms. Add a broad speed term for post-impact errors.
    m = b[..., M:]
    v2 = m[..., 2] ** 2
    y2 = m[..., 4] ** 2
    return (
        score(b)
        + (m[..., 11] == 4)
        * (0.32 / (1 + v2 / 0.45**2) + 0.18 / (1 + y2 / 0.24**2))
        * m[..., 0]
        / 0.02
    )
