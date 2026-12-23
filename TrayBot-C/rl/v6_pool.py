"""分离示范、开发和配对 PPO 工况。不复用已揭晓的道路。"""

from pathlib import Path
import sys
import numpy as np
from v5_pool import pool
from v5 import batches, manifest
from v6 import run


def cases(seed, n):
    plan = pool(seed, n)
    for i, c in enumerate(plan):
        j = i % 12
        r = np.random.default_rng(seed + i + 9000)
        s = c["spec"]
        if j == 4:
            s.update(kind="pit", mm=r.uniform(12, 38), speed=r.uniform(1.4, 2.65), sharp=False)
        if j == 6:
            s = dict(
                seed=seed + i,
                kind=r.choice(["uphill", "downhill"]),
                grade=r.uniform(6, 17),
                speed=r.uniform(1, 2.4),
            )
        if j == 8:
            s.pop("challenge")
        if j in (9, 10):
            k = next(iter(s["challenge"]))
            s["challenge"][k] *= r.uniform(0.35, 0.9)
        if i % 4 == 1:
            s.update(height_mm=int(r.integers(650, 1031)), mode=r.choice(["linear_density", "fixed_mass"]))
        c.update(id=f"{s['kind']}/{seed + i}", spec=s)
    return plan


def collect(out):
    out.mkdir()
    plan = cases(101000000, 144)
    manifest(out / "teacher.jsonl", plan)
    manifest(out / "dev.jsonl", cases(102000000, 48))
    for hz in (100, 50):
        data = []
        for part in batches(plan):
            b = run(part, hz)
            a = b.data[b.data[:, :, 114] > 0]
            data.append(np.c_[a[:, :48], a[:, 96:100]])
        a = np.concatenate(data)
        np.save(out / f"demo{hz}.npy", a)
        print(hz, len(a), a[:, 48:].std(0), np.linalg.lstsq(a[:, [19, 21]], a[:, 50], rcond=None)[0])


if __name__ == "__main__":
    collect(Path(sys.argv[1]))
