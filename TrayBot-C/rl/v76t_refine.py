"""在独立样本上续训整局策略，加密临界强度和无扰动对照。"""

import argparse
from pathlib import Path

import numpy as np
from v76s_episode import fit
from v76t import cases, drive, side
from v761_eval import simulate


def design(rng, b, seed, edges):
    specs = cases(rng, b, seed, edges)
    for i, s in enumerate(specs):
        if edges:
            if i % 4 == 0:
                s.update(
                    kind="pit",
                    sharp=False,
                    speed=rng.uniform(1.35, 2.5),
                    mm=rng.uniform(18, 43),
                    start=rng.uniform(4.2, 7.0),
                )
            elif i % 4 == 1:
                s.update(
                    kind="step",
                    sharp=True,
                    mm=rng.uniform(9, 20),
                    speed=rng.uniform(2.35, 2.99),
                )
        elif i % 6 == 0:
            s.pop("grade", None)
            s.update(speed=rng.uniform(1.6, 3.0), kind="flat", challenge={}, ms=7600)
        else:
            s.update(
                speed=rng.uniform(1.35, 3.0),
                kind="flat",
                challenge={"push_x_Ns": rng.choice([-1, 1]) * rng.uniform(1.8, 3.0)},
                ms=7600,
            )
            s.pop("grade", None)
    return specs


def reward(job):
    w, s = job
    m, x = simulate(w, s)
    if m["end"] != "time":
        return -1.5 + len(x) / 10000, 1
    e = abs(x[:, 6] - x[:, 8])
    track = e[4499:5799].mean()
    return -track - 0.25 * e[5799:7399].mean() - 0.25 * max(
        0, e[1999:4499].mean() - 0.18
    ) - 0.002 * abs(np.diff(x[3000::20, 14])).mean(), 0


def edge(job):
    w, s = job
    m, x = simulate(w, s)
    if len(x) < 4000:
        return -1.0, 1
    e = x[4000:]
    y = abs(e[:, 11])
    r = abs(e[:, 7])
    v = abs(e[:, 6] - e[:, 8])
    loss = (
        0.12 * np.minimum(r, 3).mean()
        + 0.12 * np.minimum(y, 1.0).mean()
        + 0.1 * v.mean()
        + 0.1 * e[:, 12].max()
    )
    return -loss - 0.3 * (1 - len(x) / 9400) - 0.12 * (m["end"] != "time"), int(
        m["end"] != "time"
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("base", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--edges", action="store_true")
    cli.add_argument("--seed", type=int)
    cli.add_argument("--steps", type=int, default=120)
    a = cli.parse_args()
    seed = a.seed or (1220000000 if a.edges else 1240000000)

    def perturb(w, z):
        return (side if a.edges else drive)(w, z * 0.6)

    fit(
        a.base,
        a.out,
        a.steps,
        recipe=(
            seed,
            lambda rng, b: design(rng, b, seed, a.edges),
            perturb,
            edge if a.edges else reward,
        ),
    )
