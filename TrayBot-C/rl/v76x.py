"""在同一策略上交替训练跟速及短促受推，防止分支叠加后丢掉原有能力。"""

from pathlib import Path
import argparse
import numpy as np
from v76s_episode import adapt, fit, push_cases
from v76v import project
from v761_eval import simulate


def draw(rng, b, seed):
    specs = push_cases(rng, b)
    for i, s in enumerate(specs):
        s.update(
            seed=seed + 24 * b + i,
            ms=7100,
            profile="level" if i % 2 else "follow",
            speed=rng.uniform(1.35, 3.0),
        )
        if i < 14:
            s.update(
                challenge={"push_x_Ns": rng.uniform(1.65, 2.75) * rng.choice([-1, 1])},
                speed=rng.uniform(2.0, 3.0),
            )
        elif i < 18:
            s.update(
                challenge={"push_x_Ns": rng.uniform(2.6, 3.65) * rng.choice([-1, 1])}
            )
        elif i < 20:
            s.update(
                challenge={},
                kind="uphill",
                speed=rng.uniform(1.2, 1.9),
                grade=rng.uniform(8, 16),
            )
        else:
            s.update(
                challenge={},
                speed=rng.uniform(2.4, 3.0) if i < 22 else rng.uniform(0.7, 1.8),
            )
    return specs


def reward(job):
    w, s = job
    m, x = simulate(w, s)
    if m["end"] != "time":
        return -1.5, 1
    err = abs(x[:, 6] - x[:, 8])
    start = err[1999:4499].mean()
    before = err[4499:4999].mean()
    whole = err[4499:5799].mean()
    after = err[5799:].mean()
    return -(
        whole
        + 0.6 * before
        + 0.28 * after
        + 0.35 * max(start - 0.22, 0)
        + 0.002 * abs(np.diff(x[4400::20, 14])).mean()
    ), 0


def main():
    p = argparse.ArgumentParser()
    p.add_argument("base", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--pulse", action="store_true")
    p.add_argument("--steps", type=int, default=95)
    args = p.parse_args()
    seed = 1540000000 if args.pulse else 1520000000

    def update(w, z):
        if args.pulse:
            return project(w, z * 0.48, 1)
        return adapt(w, z * 0.46)

    fit(
        args.base,
        args.out,
        args.steps,
        recipe=(seed, lambda rng, b: draw(rng, b, seed), update, reward),
    )


if __name__ == "__main__":
    main()
