"""24 路中的 14 路采用独立道路，定期切换并保留各路历史。"""

import json
import numpy as np
from v7 import ROOT
from e6 import normalize


def terrain(seed, level):
    cases = []
    for i, kind in enumerate(
        (
            "step",
            "groove",
            "pit",
            "wave",
            "uphill",
            "downhill",
            "route",
            "rough",
            "step",
            "groove",
            "pit",
            "route",
            "flat",
            "flat",
        )
    ):
        rng = np.random.default_rng(seed + i)
        u = rng.uniform
        spec = dict(
            seed=seed + i,
            kind=kind,
            speed=u(0.7, 1.5 + 1.5 * level),
            height_mm=int(rng.choice([630, 730, 830, 930, 1030])),
            mode=rng.choice(["fixed_mass", "linear_density"]),
        )
        if kind in ("step", "groove", "pit"):
            spec.update(
                side=rng.choice(["both", "left", "right"]),
                sharp=i >= 8 and kind != "pit",
                mm=u(4, 8 + level * (16 if kind == "step" else 38)),
                length=u(0.16, 0.36),
            )
        elif kind != "flat":
            spec.update(grade=u(3, 6 + 11 * level), mm=u(3, 7 + 10 * level))
            if kind in ("rough", "route"):
                spec.update(length=u(4, 6))
        if i in [0, 6, 11, 12]:
            spec.update(challenge=dict(payload_kg=u(0.1, 1 + 3 * level)))
        if i in [3, 7, 10]:
            spec.update(challenge=dict(wheel_mu=u(0.1, 0.75)))
        if i == 13:
            axis = rng.choice(["x", "y"])
            spec.update(challenge={f"push_{axis}_Ns": u(-6, 6) * level})
        if i % 2:
            spec.update(
                drop=u(0, 0.12), lag_ms=u(1, 6), latency_ms=u(4, 14), jitter_us=int(rng.integers(0, 1501))
            )
        cases.append(dict(id=f"{kind}/{seed + i}", spec=spec))
    return cases


def configure(p, seed, level):
    cases = terrain(seed, level)
    p.terrain(str(ROOT), json.dumps(list(map(normalize, cases))))
    return cases
