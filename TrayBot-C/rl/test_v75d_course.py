"""速度、横移得分方向，短局自举，三档探索与零指令保护。"""

import sys
from pathlib import Path

import numpy as np
from e6 import write
from v7 import init
from v72 import D, M
from v74 import WORLD, Grid, engine
from v75d import BASE, MEMORY, model
from v75d_course import ROADS, Sampler, score, specs
from v752_eval import FAST


def check(out):
    init(650000000)
    a = np.zeros((48, 4, M + 28), "f")
    a[..., -28] = 0.02
    for col in [5, 15]:
        b = a.copy()
        b[..., -28 + col] = [0, 0.05, 0.1, 0.2]
        r = score(b)
        assert (np.diff(r[:ROADS], axis=1) < 0).all()
        if col == 15:
            assert (np.diff(r[ROADS:], axis=1) == 0).all()
    w = model("cpu").actor.export()
    z = np.random.default_rng(650000000).standard_normal((48, 800, 4), dtype="f")
    rows = []
    for std in [
        [0.035, 0.06, 0.017, 0.020],
        [0.08, 0.10, 0.018, 0.022],
        [0.12, 0.14, 0.018, 0.022],
    ]:
        plan = specs(12)
        b = Sampler(plan).sample(w, z * np.array(std, "f"), Grid())
        m = b[..., -28:]
        idx = np.where(m[:, :, 1] != 0, np.arange(800), 799).min(1)
        end = m[np.arange(48), idx, 1]
        short = np.flatnonzero(idx == 449)
        assert len(short) and (end[short] == 1).all()
        for j in short:
            assert plan[j]["truncate_steps"] == 450
            assert b[j, 449, 208 : 208 + D].any() and m[j, 450, 26] == 1
        rows.append(
            {
                "std": str(std),
                "road_fail": sum(end[:ROADS] > 1),
                "flat_fail": sum(end[ROADS:] > 1),
                "flat_rms_mm": np.sqrt(m[ROADS:, :, 2].mean()) * 1000,
                "bootstraps": len(short),
            }
        )
    write(out, rows)
    # Even nonzero new weights must give identical cold parking, for every geometry.
    w[-2048:] = np.random.default_rng(3).normal(0, 0.01, 2048)
    for half in (False, True):
        plan = [
            dict(
                s,
                test="stand",
                speed=1.2,
                seed=150000000,
                ms=128000,
                yaw=0.0,
                half=half,
            )
            for s in FAST
        ]
        _, old = engine(WORLD)(plan, np.load(BASE))
        _, new = engine(MEMORY)(plan, w)
        np.testing.assert_array_equal(old, new)
    print("冷启动驻车十构型双步长逐拍一致")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
