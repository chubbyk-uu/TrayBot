"""比较 24 线程串行分组和跨组取任务。每条轨迹、每一拍噪声固定。"""

import sys
import time
from pathlib import Path

import numpy as np
from e6 import check, write
from v73 import pool
from v74 import Grid
from v75c import course
from v753 import BASE


def measure(out):
    w = np.load(BASE / "actor.npy")
    specs = [s for k in range(200, 204) for s in course(620000000, k)[1]]
    grid = Grid().cdf()
    rows = []
    rng = np.random.default_rng(621000000)
    for group in [24, 48, 96]:
        sims = [pool(specs[i : i + group]) for i in range(0, len(specs), group)]
        for sim in sims:
            sim.curriculum(grid)
        if group == 24:
            noise = rng.standard_normal((96, 1024, 4), dtype="f") * 0.02
            reference = []
        size = 6144 // group
        for j, sim in enumerate(sims):
            times = []
            arrays = []
            for start in range(0, 1024, size):
                z = np.ascontiguousarray(
                    noise[j * group : (j + 1) * group, start : start + size]
                )
                t = time.monotonic()
                b = sim.rollout(w, z, 2, 1.0, 800, False)
                times.append(time.monotonic() - t)
                arrays.append(b)
            part = np.concatenate(arrays, axis=1)
            if group == 24:
                reference.append(part)
            else:
                for k, s in enumerate(np.split(part, group // 24)):
                    check(
                        np.array_equal(s, reference[j * group // 24 + k]),
                        "trajectory mismatch",
                    )
            rows.extend(
                {"lanes": group, "group": j, "chunk": k, "steps": 6144, "seconds": v}
                for k, v in enumerate(times)
            )
        print(
            group, round(98304 / sum(r["seconds"] for r in rows if r["lanes"] == group))
        )
        del sims, sim
    write(out, rows)


if __name__ == "__main__":
    measure(Path(sys.argv[1]))
