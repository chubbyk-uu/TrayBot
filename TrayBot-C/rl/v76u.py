"""V7.6-U 单轮冲击与纵向受推分开训练，两种扰动均可在任意决策拍响应。"""

import argparse
from pathlib import Path
import numpy as np
from e6 import check
from v76s_episode import edge_cases, fit, push_cases
from v761_eval import simulate
from v76t_refine import edge

SCALE = np.array(
    [
        [0.32, 0.52, 0.48, 0.68, 0.48, 0.48, 0.42, 0.6, 0.6, 0.65, 0.6, 0.52, 0.45],
        [0.28, 0.4, 0.48, 0.20, 0.24, 0.15, 0.58, 0.55, 0.32, 0.25, 0.2, 0.14, 0.14],
    ],
    "f",
)


def expand(w):
    if w.shape == (67741,):
        w = np.append(w, np.zeros(26, "f"))
    check(w.shape == (67767,) and w[67714] == 1, "expected T/U")
    return w.copy()


def project(w, z, axis):
    v = expand(w)
    v[-26:].reshape(2, 13)[axis] += SCALE[axis] * z
    return v


def draw(rng, b, seed, axis):
    cases = (push_cases if axis else edge_cases)(rng, b)
    for i, s in enumerate(cases):
        s.update(seed=seed + b * 24 + i, profile="level" if i % 2 else "follow")
        if axis:
            s.update(
                speed=rng.uniform(1.3, 3.0),
                challenge={}
                if i % 7 == 0
                else {"push_x_Ns": rng.uniform(1.6, 3.3) * rng.choice([-1, 1])},
            )
        elif i < 15:
            v = rng.uniform(2.3, 3.0)
            s.update(
                kind="step",
                speed=v,
                mm=rng.uniform(10, 23),
                start=v * rng.uniform(1.7, 2.3),
                sharp=True,
            )
    return cases


def pulse(job):
    w, s = job
    m, x = simulate(w, s)
    if m["end"] != "time":
        return -2.0 + len(x) / 8000, 1
    err = abs(x[:, 6] - x[:, 8])
    return -(
        err[4499:5799].mean()
        + 0.25 * err[5799:].mean()
        + 0.18 * err[1999:4499].mean()
        + 0.002 * abs(np.diff(x[4000::20, 14])).mean()
    ), 0


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("base", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--pulse", action="store_true")
    cli.add_argument("--steps", type=int, default=140)
    cli.add_argument("--seed", type=int)
    cli.add_argument("--scale", type=float, default=1)
    a = cli.parse_args()
    axis = int(a.pulse)
    seed = a.seed or (1300000000 if axis else 1280000000)
    fit(
        a.base,
        a.out,
        a.steps,
        recipe=(
            seed,
            lambda rng, b: draw(rng, b, seed, axis),
            lambda w, z: project(w, z * a.scale, axis),
            pulse if axis else edge,
        ),
    )
