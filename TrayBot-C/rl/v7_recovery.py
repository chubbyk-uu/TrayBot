"""独立换向回中复测，两档步长，零指令末秒车速另列。"""

from pathlib import Path
import numpy as np
from e6 import write
from v7_dev import replay
from concurrent.futures import ThreadPoolExecutor
import sys


def screen(root, weights):
    root.mkdir()

    def trial(t):
        i, half, arm, w = t
        rng = np.random.default_rng(237000000 + i)
        c = dict(seed=237000000 + i, sport=(i % 2 == 1), arena=False, id=f"continuous/{i}")
        x = np.zeros((1600, 2))
        # Independent initial direction, pulse lengths, speed, turn rate and sign.
        k = 85
        for j in range(8):
            t = int(rng.integers(60, 140))
            if j % 3 != 2:
                x[k : k + t] = [rng.choice([-1.0, 1.0]) * rng.uniform(0.65, 1.0), rng.uniform(-1, 1)]
            k += t
        x *= [1.9, 2.0] if c["sport"] else [1.2, 0.6]
        m, a = replay(c, w, half, x)
        done = m["end"] == "time"
        return dict(
            id=i,
            sport=c["sport"],
            half=half,
            arm=arm,
            end=m["end"],
            seconds=len(a) / 1000,
            peak=m["ball_peak_mm"],
            tilt=np.rad2deg(a[:, 12].max()),
            speed=np.abs(a[:, 6] - a[:, 8]).mean(),
            stop=np.abs(a[-1000:, 6]).mean() if done else None,
            settled=bool(done and np.abs(a[-1000:, 6]).mean() < 0.05),
        )

    with ThreadPoolExecutor(20) as ex:
        rows = list(
            ex.map(trial, [(i, h, arm, w) for arm, w in weights for h in [False, True] for i in range(32)])
        )
    write(root / "recovery.tsv", rows)
    from collections import Counter

    print(Counter((r["arm"], r["sport"], r["half"], r["end"]) for r in rows))


def surface(root, w):
    from v41_idle import stick

    rows = []
    for h in (False, True):
        for arena in (False, True):
            m, x = replay(dict(id="pad", seed=0, sport=False, arena=arena), w, h, stick())
            rows.append(
                dict(
                    arena=arena,
                    half=h,
                    end=m["end"],
                    duration=m["duration_s"],
                    peak=m["ball_peak_mm"],
                    x=x[-1, 10],
                    y=x[-1, 11],
                )
            )
    write(root / "surface.tsv", rows)


if __name__ == "__main__":
    screen(Path(sys.argv[1]), [(f"a{i}", np.load(v)) for i, v in enumerate(sys.argv[2:])])
    surface(Path(sys.argv[1]), np.load(sys.argv[-1]))
