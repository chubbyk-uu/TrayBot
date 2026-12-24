"""V7.5-C 续训。每组保留 14 条随机道路与十种构型各一条平地。"""

from e6 import normalize
from v7_terrain import terrain
from v73 import pool
from v74 import WORLD

SEED = 510000000
TOTAL = 9766
INTERVAL = 25
ROADS = 14


def course(seed, bank):
    # Reserve disjoint seeds even if every decision ends the episode.
    start = seed + 24 * 256 * INTERVAL * bank
    level = min(1.0, 0.1 + 0.9 * bank * INTERVAL / (0.45 * TOTAL))
    cases = terrain(start, level)
    specs = [dict(normalize(c), task=3, features=WORLD) for c in cases]
    for j in range(10):
        specs.append(
            {
                "seed": start + ROADS + j,
                "kind": "flat",
                "speed": 1.2,
                "task": 0,
                "height": 630 + 100 * (j // 2),
                "mode": ("fixed_mass", "linear_density")[j % 2],
                "rotate": True,
                "features": WORLD,
            }
        )
    return level, specs


class Course:
    def __init__(self, specs):
        self.sim = pool(specs)

    def sample(self, w, noise, grid):
        self.sim.curriculum(grid.cdf())
        # Stage 2 controls the flat curriculum and cold/warm parking alternation.
        # Road geometry, speed and domain randomization come from the fixed specs.
        b = self.sim.rollout(w, noise, 2, 1.0, 800, False)
        grid.update(b[ROADS:])
        return b
