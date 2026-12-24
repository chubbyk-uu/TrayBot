"""压缩的策略空间。横向与纵向各学一组系数，训练和复测走同一 C++ 接口。"""

import argparse
from pathlib import Path

import numpy as np
from e6 import check
from v76s_episode import edge_cases, edge_reward, fit, push_cases
from v76s_road import BASE
from v761_eval import simulate

AXIAL = np.array(
    [0.55, 0.26, 0.14, 0.18, 0.45, 0.10, 0.025, 0.5, 0.65, 0.25, 0.13, 0.2, 0.38], "f"
)
LATERAL = np.array(
    [0.40, 0.50, 0.62, 0.53, 0.27, 0.28, 0.35, 0.36, 0.72, 0.32, 0.36, 0.24, 0.28], "f"
)


def extend(w):
    if w.shape == (67715,):
        w = np.append(w, np.zeros(26, "f"))
    check(w.shape == (67741,) and w[67714] == 1, "expected a centered policy")
    return w.copy()


def side(w, z):
    v = extend(w)
    v[-13:] += LATERAL * z
    return v


def drive(w, z):
    v = extend(w)
    v[-26:-13] += AXIAL * z
    return v


def cases(rng, b, seed, edges):
    specs = (edge_cases if edges else push_cases)(rng, b)
    for i, s in enumerate(specs):
        s["seed"] = seed + 24 * b + i
        if edges:
            if i % 3 == 0:
                s.update(
                    kind="step",
                    sharp=True,
                    speed=rng.uniform(2.35, 3.0),
                    mm=rng.uniform(9, 23),
                )
            if i % 6 == 1:
                s.update(
                    kind="groove",
                    sharp=True,
                    speed=rng.uniform(2.2, 3.0),
                    mm=rng.uniform(24, 46),
                )
        else:
            if i % 5 == 0:
                s.update(
                    kind="uphill",
                    grade=rng.uniform(9, 16),
                    speed=rng.uniform(1.2, 1.85),
                    challenge={},
                )
            elif i % 5 == 1:
                s.update(kind="flat", speed=rng.uniform(2.75, 3.0), challenge={})
            else:
                s.update(
                    speed=rng.uniform(1.4, 3.0),
                    challenge={
                        "push_x_Ns": rng.choice([-1, 1]) * rng.uniform(1.6, 3.6)
                    },
                )
    return specs


def objective(job):
    w, s = job
    m, x = simulate(w, s)
    if m["end"] != "time":
        return -2 + len(x) / 8000, 1
    e = abs(x[:, 6] - x[:, 8])
    penalty = (
        0.35 * e[1999:4499].mean() + e[4499:5799].mean() + 0.42 * e[5799:7099].mean()
    )
    return -penalty - 0.012 * abs(np.diff(x[2000::20, 14])).mean(), 0


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--base", type=Path, default=BASE.parent / "actor.npy")
    cli.add_argument("--edges", action="store_true")
    cli.add_argument("--steps", type=int, default=110)
    cli.add_argument("--seed", type=int)
    a = cli.parse_args()
    seed = a.seed or (1180000000 if a.edges else 1200000000)
    recipe = (
        seed,
        lambda rng, b: cases(rng, b, seed, a.edges),
        side if a.edges else drive,
        edge_reward if a.edges else objective,
    )
    fit(a.base, a.out, a.steps, recipe=recipe)
