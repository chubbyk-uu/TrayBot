"""在三个训练种子上对照相同的长短时跟速增益。每格都跑完整开发清单。"""

from pathlib import Path
import sys
import numpy as np
from v4 import load
from v41_gain import adjust
from v41_eval import evaluate

# First scale applies to all taps. Second multiplies only the 300 ms summary.
PAIRS = ((1.06, 1.2), (1.12, 1.2), (1.18, 1.2))


def compare(out, folder):
    out.mkdir()
    paths = {}
    for i, (gain, slow) in enumerate(PAIRS):
        for j in range(3):
            w = adjust(adjust(load(folder / f"trim-{j}.npz"), gain), slow, True)
            key = f"m{i * 3 + j}"
            paths[key] = out / f"{key}.npz"
            np.savez(paths[key], weights=w, hz=200, ema=True)
    evaluate(out / "eval", paths)


if __name__ == "__main__":
    compare(Path(sys.argv[1]), Path(sys.argv[2]))
