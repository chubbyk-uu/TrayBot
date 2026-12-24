"""在开始 PPO 更新之前，逐决策拍核对道路采样与独立评测。"""

import numpy as np
import torch
from e6 import REF
from v74 import WORLD, Grid, engine
from v75c import ROADS, SEED, Course, course
from v753 import BASE, RETENTION, calibrate, compare


def check():
    torch.set_num_threads(1)
    base = np.load(BASE / "actor.npy")
    w = calibrate(base, [RETENTION] * 4)
    np.testing.assert_array_equal(w, np.load(REF / "rl-v753/actor.npy"))
    compare(base, w)
    tasks = set()
    for bank, weights in [(0, base), (200, w)]:
        level, specs = course(SEED, bank)
        sim = Course(specs)
        grid = Grid()
        b = np.concatenate(
            [sim.sample(weights, np.zeros((24, n, 4), "f"), grid) for n in (256, 544)],
            axis=1,
        )
        assert b.shape == (24, 800, 436)
        m = b[..., -28:]
        live = m[:, :-1, 1] == 0
        np.testing.assert_array_equal(b[:, :-1, 200:400][live], b[:, 1:, :200][live])
        start = m[..., 26] == 1
        assert not b[..., 18:22][start].any()
        tasks.update(m[ROADS:, :, 21].ravel())
        rows, traces = engine(WORLD)(specs[:ROADS], weights)
        total = 0
        for i, (r, t) in enumerate(zip(rows, traces, strict=True)):
            n = r["counts"]["physics"]
            ends = np.flatnonzero(m[i, :, 1])
            assert ends.size and ends[0] + 1 == (n + 19) // 20, (i, r["end"], n, ends)
            idx = np.r_[19:n:20]
            if n % 20:
                idx = np.append(idx, n - 1)
            y = m[i, : len(idx)]
            np.testing.assert_array_equal(
                y[:, [14, 15, 16, 17, 19, 27]], t[idx][:, [3, 4, 5, 6, 0, 1]]
            )
            np.testing.assert_array_equal(
                np.rint(y[:, 0] * 1000), np.diff(np.r_[-1, idx])
            )
            np.testing.assert_allclose(
                y[:, 3] * 1000, np.maximum.reduceat(t[:n, 8], np.r_[0:n:20]), atol=2e-5
            )
            total += len(idx)
        print(level, len(rows), total, "决策拍一致")
    assert tasks == {0, 1, 2, 3}, tasks


if __name__ == "__main__":
    check()
