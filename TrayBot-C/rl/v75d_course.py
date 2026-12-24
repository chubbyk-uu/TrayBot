"""48 条连续轨迹，24 线程取任务。训练截断不改变原始指令或正式评分。"""

import numpy as np
from e6 import normalize
from v7_terrain import terrain
from v75c import Course
from v75d import MEMORY
from v751 import reward

SEED = 650000000
PERIOD = 48
ROADS = 36
LANES = 48
HORIZON = 128
BUDGET = 1200


def specs(bank, seed=SEED):
    start = seed + bank * LANES * HORIZON * PERIOD
    level = min(1.0, 0.35 + 0.65 * bank / 8)
    roads = []
    for j in range(3):
        for c in terrain(start + 14 * j, level):
            s = normalize(c)
            if j == 2 and s["kind"] not in (
                "step",
                "groove",
                "uphill",
                "downhill",
                "flat",
            ):
                continue
            roads.append(s)
    assert len(roads) == ROADS
    for j, s in enumerate(roads):
        s.update(seed=start + j, task=3, features=MEMORY, seed_stride=LANES)
        rng = np.random.default_rng(start + 100000 + j)
        if s["kind"] in ("step", "groove", "pit"):
            if rng.random() < 0.55:
                s["speed"] = rng.uniform(2.45, 3.0)
            s["start"] = rng.uniform(1.65, 2.35) * s["speed"]
            if rng.random() < 0.6:
                s["truncate_steps"] = 450
        ch = s.get("challenge", {})
        if "wheel_mu" in ch and bank < 8:
            ch["wheel_mu"] = rng.uniform(0.35, 0.75)
    for j in range(LANES - ROADS):
        k = (j + 2 * bank) % 10
        roads.append(
            {
                "task": 0,
                "rotate": True,
                "features": MEMORY,
                "kind": "flat",
                "speed": 1.2,
                "seed": start + ROADS + j,
                "seed_stride": LANES,
                "height": 630 + k // 2 * 100,
                "mode": ("fixed_mass", "linear_density")[k % 2],
            }
        )
    return roads


class Sampler:
    def __init__(self, plan):
        self.sim = Course(plan).sim

    def sample(self, w, noise, grid):
        self.sim.curriculum(grid.cdf())
        b = self.sim.rollout(w, noise, 2, 1.0, 800, False)
        grid.update(b[ROADS:])
        return b


def score(b):
    # All road lanes are straight. The reference for scripted turns and
    # continuous manual driving stays in the original reward. No future samples.
    m = b[..., -28:]
    r = reward(b)
    road = m[:ROADS]
    lateral = road[..., 15] ** 2
    speed = road[..., 5] ** 2
    r[:ROADS] -= (
        (0.24 * speed / (0.18**2 + speed) + 0.4 * lateral / (0.22**2 + lateral))
        * road[..., 0]
        / 0.02
    )
    return r
