"""从 U 的中等冲量区间继续训练，配对无推平地和高负载。"""

import sys
from pathlib import Path
from v76s_episode import fit, push_cases
from v76u import project
from v761_eval import simulate
import numpy as np

SEED = 1320000000


def draw(rng, b):
    specs = push_cases(rng, b)
    for i, s in enumerate(specs):
        s.update(
            ms=6800,
            seed=SEED + 24 * b + i,
            profile="follow" if i % 2 else "level",
            speed=rng.uniform(1.6, 3.0) if i % 3 else rng.uniform(2.4, 3.0),
        )
        if i < 18:
            s.update(
                challenge={"push_x_Ns": rng.uniform(1.5, 2.6) * rng.choice([-1, 1])}
            )
        elif i < 22:
            s.update(
                challenge={"push_x_Ns": rng.uniform(2.6, 3.6) * rng.choice([-1, 1])}
            )
        else:
            s.update(challenge={})
    return specs


def loss(job):
    w, s = job
    m, x = simulate(w, s)
    if m["end"] != "time":
        return -1.0, 1
    v = abs(x[:, 6] - x[:, 8])
    e = v[4499:5799].mean()
    return -e - 0.20 * v[5799:].mean() - 0.05 * v[1999:4499].mean() - 0.002 * abs(
        np.diff(x[4300::20, 14])
    ).mean(), 0


if __name__ == "__main__":
    fit(
        Path(sys.argv[1]),
        Path(sys.argv[2]),
        120,
        recipe=(SEED, draw, lambda w, z: project(w, z * 0.32, 1), loss),
    )
