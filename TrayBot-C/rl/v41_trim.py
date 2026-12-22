"""在独立 32 秒零速训练局拟合最后一层双轮公共偏置。部署时不再调整。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import numpy as np
from e6 import check, write
from manual import run
from student import SIZE
from v4 import load


def shift(w, delta):
    new = w.copy()
    new[SIZE - 4 : SIZE - 2] += delta
    return new


def calibrate(folder, paths):
    folder.mkdir()
    rows = []
    for j, path in enumerate(paths):
        w = load(path)

        def one(delta, w=w, j=j):
            c = dict(seed=86000000 + j, id="neutral", sport=False, arena=False)
            m, x, _ = run(c, ("student", shift(w, delta)), False, np.zeros((3200, 2)), enhanced=True)
            check(m["end"] == "time", "标定局失稳")
            return float(np.mean(x[4000:, 6]))

        center = 0.0
        with ThreadPoolExecutor(13) as pool:
            for iteration, span in enumerate((0.003, 0.0003)):
                d = np.linspace(-span, span, 13) + center
                drift = np.array(list(pool.map(one, d)))
                for step, v in zip(d, drift, strict=True):
                    rows.append(dict(arm=f"m{j}", iteration=iteration, bias=step, speed=v))
                center = d[np.argmin(abs(drift))]
        np.savez(folder / f"trim-{j}.npz", weights=shift(w, center), hz=200, ema=True)
        print(j, center, min(abs(drift)))
    write(folder / "calibration.tsv", rows)


if __name__ == "__main__":
    calibrate(Path(sys.argv[1]), [Path(p) for p in sys.argv[2:]])
