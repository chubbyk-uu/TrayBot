"""迁移站立模型的输入单位。新观测初始权重为零，动作映射在零点一阶一致。"""

from pathlib import Path
import sys
import numpy as np
from e6 import write
from v7_a import evaluate, parked, summary
from v7 import ROOT, pool, D


def migrate():
    w = np.load(ROOT / "reference/rl-v7/phase-a/actor-3000.npy")
    old = w[: 256 * 140].reshape(256, 140)
    new = np.zeros((256, D), "f")
    for i in range(6):
        f = new[:, 25 * i : 25 * i + 22]
        f[:] = old[:, 22 * i : 22 * i + 22]
        f[:, 2] /= 0.6
        f[:, 18:20] *= 36 / 8
        f[:, 20:22] *= 0.48 / 0.22
    new[:, 150:158] = old[:, 132:]
    return np.r_[new.ravel(), w[256 * 140 :]]


if __name__ == "__main__":
    z = Path(sys.argv[1])
    z.mkdir()
    w = migrate()
    np.save(z / "start.npy", w)
    dev, park = [], []
    for half in [False, True]:
        rows = evaluate(pool(train=False, half=half), w, 0, half, z)
        dev.extend(rows)
        print(summary(rows))
        park.append(parked(w, half, z))
        print(park[-1])
    write(z / "dev.tsv", dev)
    write(z / "park.tsv", park)
    assert all(r["end"] == 1 and r["ball_mm"] < 10 for r in dev + park)
