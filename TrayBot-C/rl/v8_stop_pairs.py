"""冻结 Actor 的配对采样。两局从同一复位开始，仅一拍探索取反，后续共用随机数。"""

import argparse
import time
from pathlib import Path

import numpy as np
from v8_stop_train import B, Sampler, pack, plan, sac, seed


def sample(start, first_bank, repeats, weights):
    # All lanes are new training draws. No state restoration or terrain edits.
    rng = np.random.default_rng(seed(start) + first_bank * 500)
    for j in range(repeats):
        ss = [
            s
            for bank in range(first_bank + j * 4, first_bank + j * 4 + 4)
            for s in plan(start, bank)
            if s["task"] in ("slope_stop", "hold", "positive", "negative")
        ]
        when = int(rng.integers(755, 1024))
        before = rng.standard_normal((len(ss), when, 4), dtype="f")
        future = rng.standard_normal((len(ss), 128, 4), dtype="f")
        a = rng.uniform(0.6, 1.5, len(ss))
        sides = []
        for sign in (-1, 1):
            pool = Sampler(ss)
            sac.sample(pool, weights, before, B)
            future[:, 0, 0] = sign * a
            rows, extra = sac.sample(pool, weights, future, B)
            z = pack(rows, extra, -1).reshape(len(ss), 128, -1)
            ret = z[:, :, sac.R] @ sac.GAMMA ** np.arange(128)
            valid = (z[:, 0, sac.TAG + 2] == 0) & (z[:, :, sac.R + 1] == 0).all(1)
            sides.append((z[:, 0, : sac.R], ret, valid))
        x, y = sides
        np.testing.assert_array_equal(x[0][:, : sac.STATE], y[0][:, : sac.STATE])
        yield (x[0], y[0], y[1] - x[1], x[2] & y[2], np.array([s["seed"] for s in ss]))


if __name__ == "__main__":
    from v8_stop import FineTune

    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--start", type=int, default=8050)
    args = p.parse_args()
    net = FineTune(device="cpu")
    net.start(args.start)
    begin = time.monotonic()
    sets = list(sample(args.start, 34, 14, net.actor.native()))
    np.savez(
        args.out,
        x=np.concatenate([r[0] for r in sets]),
        y=np.concatenate([r[1] for r in sets]),
        dr=np.concatenate([r[2] for r in sets]),
        valid=np.concatenate([r[3] for r in sets]),
        seeds=np.concatenate([r[4] for r in sets]),
        test_at=sum(len(r[0]) for r in sets[:11]),
    )
    print("paired", sum(len(r[0]) for r in sets), time.monotonic() - begin)
