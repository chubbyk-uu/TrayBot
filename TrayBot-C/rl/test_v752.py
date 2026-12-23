"""Exercise the unchanged prefix, EMA, step shortening and GPU tail update."""

import numpy as np
import torch
from e6 import REF
from v7 import init
from v74 import WORLD, Grid, Sampler, agent
from v751 import reward
from v752 import START, TOTAL, Average, schedule, shorten


def check():
    assert schedule(START) == {}
    assert schedule(TOTAL) == {"actor_lr": 2.5e-5, "kl_stop": 0.015}
    assert schedule(START + 1)["actor_lr"] > schedule(TOTAL)["actor_lr"]
    w = np.load(REF / "rl-v75/stage1/actor.npy")
    avg = Average(w)
    avg.update(w + 1)
    np.testing.assert_allclose(avg.weights, w + 1 / 64, atol=2e-8)
    assert not np.shares_memory(avg.weights, w)

    x = torch.tensor([1.0], requires_grad=True)
    before = x.data_ptr()
    kl, n = shorten([x], [torch.zeros_like(x)], lambda: x.square().item(), 1.0)
    assert n == 3 and kl == 1 / 64 and x.data_ptr() == before

    seed = 450000000
    rng = np.random.default_rng(seed)
    init(seed)
    a = agent(WORLD, w, wide=True)
    a.reward_fn = reward
    sim = Sampler(2, seed, WORLD, 1)
    grid = Grid()
    for i in (1, START + 1, TOTAL):
        noise = (
            rng.standard_normal((24, 256, 4), dtype="f")
            * a.actor.log_std.detach().exp().cpu().numpy()
        )
        b = sim.sample(a.actor.export(), noise, 0.25, False, grid)
        report = a.update(b, i / TOTAL, **schedule(i))
        assert np.isfinite(list(report.values())).all()
        if i > START:
            assert report["kl"] <= 0.025 and report["lr"] == schedule(i)["actor_lr"]
        else:
            assert report["minibatches"] == report["epochs"] * 4
        print(i, report)


if __name__ == "__main__":
    check()
