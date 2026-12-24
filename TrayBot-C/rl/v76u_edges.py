"""提高短时单轮冲击占比，保留双向沟槽作为对照。"""

import sys
from pathlib import Path
import numpy as np
from v76s_episode import fit
from v76u import draw, project
from v761_eval import simulate

SEED = 1340000000


def sample(rng, b):
    specs = draw(rng, b, SEED, 0)
    for i, s in enumerate(specs):
        v = rng.uniform(2.4, 3.0)
        s.update(
            ms=8050,
            speed=v,
            start=rng.uniform(1.76, 2.28) * v,
            height=int(rng.integers(715, 946)),
            sharp=True,
        )
        if i < 20:
            s.update(kind="step", mm=rng.uniform(11, 20))
        else:
            s.update(kind="groove", mm=rng.uniform(25, 46))
    return specs


def loss(job):
    w, s = job
    m, x = simulate(w, s)
    v = x[4499:]
    if not len(v):
        return -2.0, 1
    loss = (
        0.00025 * (8050 - len(x))
        + 0.25 * v[:, 12].max()
        + 0.5 * v[:, 12].mean()
        + 0.1 * abs(v[:, 7]).mean()
        + 0.13 * abs(v[:, 11]).mean()
        + 0.15 * abs(v[:, 6] - v[:, 8]).mean()
    )
    return -loss - 0.12 * (m["end"] != "time"), int(m["end"] != "time")


if __name__ == "__main__":
    fit(
        Path(sys.argv[1]),
        Path(sys.argv[2]),
        140,
        recipe=(SEED, sample, lambda w, z: project(w, z * 0.8, 0), loss),
    )
