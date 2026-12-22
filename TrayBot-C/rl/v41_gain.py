"""在整组开发工况上对照统一的速度误差输入增益。所有场景共用一组网络权重。"""

import sys
from pathlib import Path
import numpy as np
from student import HIDDEN, INPUTS, FRAMES, CHANNELS
from v4 import load
from v41_eval import evaluate


def adjust(w, factor, slow=False):
    out = w.copy()
    layer = out[: HIDDEN * INPUTS].reshape(HIDDEN, INPUTS)
    # Instantaneous errors and the two EMA summaries share the same unit.
    indices = [278] if slow else [j * CHANNELS + 5 for j in range(FRAMES)] + [271, 278]
    layer[:, indices] *= factor
    return out


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir()
    w = load(sys.argv[2])
    paths = {}
    slow = "--slow" in sys.argv
    for i, scale in enumerate([0.5, 0.8, 1.2, 1.5] if slow else [0.95, 1.05, 1.10, 1.15]):
        path = dest / f"gain-{i}.npz"
        np.savez(path, weights=adjust(w, scale, slow), hz=200, ema=True)
        paths[f"m{i}"] = path
    evaluate(dest / "eval", paths)
