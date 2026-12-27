"""计时专用。在相同训练工况中回放已经生成的采样噪声，不作评分或选模。"""

import argparse
from pathlib import Path
from time import monotonic

import numpy as np
from v8_archive import save
from v8_sac import sample
from v8_stop import parent
from v8_tray import SEED, bounds
from v76pure_sample import Sampler
from v76split_train import split_plan
from v76tray_joint import plan


def run(root, out):
    drive = parent(8050)
    tray = np.load(root / "ema-1500.npy")
    # Use a copy with a constant spread logit for the sampler timing only.
    # The same raw additive noise replays every single action on the alternate path.
    spread = np.zeros_like(tray)
    rows = []
    for name, specs in [("flat", split_plan(30, 1.0)), ("mixed", plan(30, base=SEED))]:
        rng = np.random.default_rng(SEED)
        assert len(specs) == 48
        normal = [rng.standard_normal((48, 128, 4), dtype="f") for _ in range(9)]
        # Warm each path once and time alternating pairs to reduce clock bias.
        a = Sampler(specs)
        b = Sampler(specs)
        cache = Sampler(specs)
        for i, z in enumerate(normal):
            _, data = sample(cache, (tray, spread), z, bounds(1500), frozen=drive)
            noise = np.zeros_like(z)
            noise[..., 2:] = z[..., 2:] * data[..., 2:4]
            clocks = {}
            for mode in ("record", "replay") if i % 2 else ("replay", "record"):
                start = monotonic()
                if mode == "record":
                    logged, _ = sample(a, (tray, spread), z, bounds(1500), frozen=drive)
                else:
                    direct = b.collect(drive, tray, noise)
                clocks[mode] = monotonic() - start
            assert logged.tobytes() == direct.tobytes()
            if i:
                rows.append(dict(course=name, batch=i, steps=6144, **clocks))
        print(
            name,
            {k: round(np.mean([r[k] for r in rows if r["course"] == name]), 4) for k in clocks},
        )
    save(out, rows)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("train", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    run(a.train, a.out)
