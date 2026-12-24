"""V7.6 固定球底盘的可选观测与反馈。旧归档保持原行为。"""

import argparse
from pathlib import Path

import numpy as np
from e6 import REF, check

BASE = REF / "rl-v76/v/best-v/actor.npy"
SHAPED = 1
TURN = SHAPED | 2
OPTIONS = {"heading": SHAPED, "turn": TURN}


def variant(flags):
    w = np.load(BASE)
    check(w.shape == (67768,) and w[-27] == 2 and w[67714] == 1, "expected V")
    check(flags in OPTIONS.values() or flags == 0, "unknown V7.6 configuration")
    return np.concatenate((w, np.array([76, flags], dtype=w.dtype)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("option", choices=OPTIONS)
    parser.add_argument("dest", type=Path)
    args = parser.parse_args()
    with args.dest.open("xb") as out:
        np.save(out, variant(OPTIONS[args.option]))
