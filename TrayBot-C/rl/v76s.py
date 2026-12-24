"""V7.6-S 底盘。保留原传感器约定，把驻车和盘面角速度调整折入首层。"""

import argparse
from pathlib import Path

import numpy as np
from e6 import REF, check
from v76r import center
from v761_train import D

BASE = REF / "rl-v76/r-flat/ema.npy"


def initial(path=BASE):
    w = np.load(path)
    check(w.shape == (67714,), "R chassis layout")
    first = w[: D * 256].reshape(256, D)
    first[:, 123] *= -1
    first[:, 15:114:19] *= 0.5
    return w


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    args = cli.parse_args()
    args.out.mkdir()
    w = initial()
    np.save(args.out / "ema.npy", w)
    np.save(args.out / "actor.npy", center(w)[0])
