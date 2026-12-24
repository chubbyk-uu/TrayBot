"""整局训练 13 拍因果滤波器，连续两拍的差动权重控制施力和收力。"""

import argparse
from pathlib import Path
import numpy as np
from e6 import check
from v76s_episode import fit
from v76v import cases, score


def expand(w):
    if w.shape == (67741,):
        w = np.concatenate([w, np.array([3], "f"), np.zeros(26, "f")])
    check(w.shape == (67768,) and w[-27] == 3 and w[67714] == 1, "expected T/W")
    return w.copy()


def project(w, z, axis):
    v = expand(w)
    # Delay differences give zero steady response unless the last term is nonzero.
    gain = 0.48 if axis else 0.26
    kernel = v[-26:].reshape(2, 13)[axis]
    kernel += gain * z
    kernel[1:] -= gain * z[:-1]
    return v


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("base", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--pulse", action="store_true")
    cli.add_argument("--steps", type=int, default=110)
    cli.add_argument("--seed", type=int)
    cli.add_argument("--scale", type=float, default=1.0)
    a = cli.parse_args()
    axis = int(a.pulse)
    seed = a.seed or (1500000000 if axis else 1480000000)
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
