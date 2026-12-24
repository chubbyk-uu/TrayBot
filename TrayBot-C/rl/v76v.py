"""只训练由名义受力估计驱动的反馈，水平和随动各占一半。"""

import argparse
from pathlib import Path
import numpy as np
from e6 import check
from v76s_episode import fit
from v76t_grade import draw as grade
from v76u_refine import draw as pushes
from v761_eval import simulate

SCALE = np.array(
    [
        [0.28, 0.14, 0.14, 0.35, 0.18, 0.27, 0.16, 0.22, 0.11, 0.045, 0.28, 0.32, 0.14],
        [0.75, 0.60, 0.30, 0.26, 0.55, 0.34, 0.80, 0.30, 0.27, 0.48, 0.36, 0.52, 0.33],
    ],
    "f",
)


def expand(w):
    if w.shape == (67741,):
        w = np.concatenate([w, np.array([2], "f"), np.zeros(26, "f")])
    check(w.shape == (67768,) and w[-27] == 2 and w[67714] == 1, "expected T/V")
    return w.copy()


def project(w, z, axis):
    v = expand(w)
    v[-26:].reshape(2, 13)[axis] += SCALE[axis] * z
    return v


def cases(rng, b, seed, axis):
    specs = (pushes if axis else grade)(rng, b)
    for i, s in enumerate(specs):
        s["seed"] = seed + 24 * b + i
        if not axis and 14 <= i < 20:
            s.update(
                kind="route",
                length=rng.uniform(4.7, 5.4),
                mm=rng.uniform(4, 10),
                grade=rng.uniform(7, 16),
                speed=rng.uniform(1.15, 1.85),
                challenge={"payload_kg": rng.uniform(0, 3.4)},
            )
    return specs


def score(job):
    w, s = job
    m, x = simulate(w, s)
    if m["end"] != "time":
        return -2 + len(x) / 8000, 1
    e = abs(x[:, 6] - x[:, 8])
    steady = e[4499:5799].mean()
    tail = e[5799:].mean()
    shake = abs(np.diff(x[4000::20, 14])).mean()
    return -steady - (0.35 if s["kind"] == "flat" else 0.55) * tail - 0.12 * e[
        1999:4499
    ].mean() - 0.003 * shake, 0


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("base", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--pulse", action="store_true")
    cli.add_argument("--steps", type=int, default=120)
    cli.add_argument("--seed", type=int)
    cli.add_argument("--scale", type=float, default=1.0)
    a = cli.parse_args()
    axis = int(a.pulse)
    seed = a.seed or (1420000000 if axis else 1400000000)
    fit(
        a.base,
        a.out,
        a.steps,
        recipe=(
            seed,
            lambda rng, b: cases(rng, b, seed, axis),
            lambda w, z: project(w, z * a.scale, axis),
            score,
        ),
    )
