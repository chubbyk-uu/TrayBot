"""让纵向反馈在不同方向坡道、载荷和冲量中共同训练。"""

from pathlib import Path
import sys
import numpy as np
from v76s_episode import fit, push_cases
from v76t import drive
from v761_eval import simulate

SEED = 1260000000


def draw(rng, b):
    specs = push_cases(rng, b)
    for i, s in enumerate(specs):
        s.update(seed=SEED + 24 * b + i, profile="level" if i % 2 else "follow")
        if i < 14:
            s.update(
                kind="uphill" if i < 11 else "downhill",
                grade=rng.uniform(7, 17),
                speed=rng.uniform(1.1, 2.0),
                challenge={} if i % 3 else {"payload_kg": rng.uniform(0.2, 3.2)},
            )
        elif i < 20:
            s.update(
                kind="flat",
                challenge={"push_x_Ns": rng.choice([-1, 1]) * rng.uniform(1.5, 3.1)},
            )
        else:
            s.update(speed=rng.uniform(2.3, 3.0), challenge={})
    return specs


def objective(job):
    w, s = job
    m, x = simulate(w, s)
    if m["end"] != "time":
        return -2 + len(x) / 8000, 1
    e = abs(x[:, 6] - x[:, 8])
    return -(
        0.45 * e[1999:4499].mean()
        + e[4499:5799].mean()
        + 0.70 * e[5799:].mean()
        + 0.007 * abs(np.diff(x[3000::20, 14])).mean()
    ), 0


def change(w, z):
    return drive(w, z * 0.55)


if __name__ == "__main__":
    fit(
        Path(sys.argv[1]),
        Path(sys.argv[2]),
        140,
        recipe=(SEED, draw, change, objective),
    )
