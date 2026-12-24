"""固定系数的强度对照，用 48 场水平和随动盘核对新增失分。"""

from pathlib import Path
import sys
import numpy as np
from v76v_compare import merge, screen


def variants(v, p):
    w = merge(v, p)
    result = {}
    for a, b in [(1.0, 0.0), (1.25, 0.0), (1.50, 0.0), (1.0, 1.0), (1.25, 0.5)]:
        name = f"{a:.2f}-{b:.2f}"
        t = w.copy()
        t[-26:-13] *= a
        t[-13:] *= b
        result[name] = t
    return result


if __name__ == "__main__":
    x, y, d = map(Path, sys.argv[1:])
    screen(d, variants(np.load(x), np.load(y)))
