import numpy as np
import torch
from v761_eval import actor, simulate
from v761_train import D, M, S
from v761b_course import BASE, OFFSET, SEED, course, pool, road_score, states


def check():
    w = np.load(BASE)
    for j in range(40):
        plan = course(j)
        assert sum("rotate" in s for s in plan) == 12
        for kind in (
            "uphill",
            "downhill",
            "route",
            "wave",
            "rough",
            "pit",
            "groove",
            "step",
        ):
            assert sum(s.get("kind") == kind for s in plan) >= 2
        assert len({s["seed"] for s in plan}) == 48
    plan = course(0)
    for i, s in enumerate(plan[:36]):
        s.update(steps=800, swing=False, vary=False)
        assert s["seed"] == SEED + i
    z = np.zeros((48, 400, 2), "f")
    b = pool(plan).rollout(6500, w, z)
    x, nxt = states(b)
    assert np.isfinite(b).all() and x.shape[-1] == 170
    valid = b[:, :-1, M + 1] == 0
    np.testing.assert_array_equal(nxt[:, :-1][valid], x[:, 1:][valid])
    assert (x[:36, :, S : S + 9].sum(-1) == 1).all() and (x[36:, :, S:] == 0).all()
    net = actor(w).float()
    q = torch.from_numpy(x[:, ::8].copy())
    mu = net(q[..., :D]).detach()
    q[..., D:] = torch.randn_like(q[..., D:])
    torch.testing.assert_close(net(q[..., :D]), mu, rtol=0, atol=0)
    np.testing.assert_allclose(mu, b[:, ::8, 2 * S : 2 * S + 2], atol=2e-5)
    for i in (0, 1, 4, 5, 7, 24, 25, 26, 32, 34):
        _, t = simulate(w, dict(plan[i], audit=True))
        n = min(400, len(t) // 20)
        np.testing.assert_array_equal(
            t[19::20, 6:8][:n].astype("f"), b[i, :n, M + 12 : M + 14]
        )
        if i in (26, 32):
            assert np.count_nonzero(t[:, 37:39]) == 50
            assert np.count_nonzero(t[:5000, 37:39]) == 0
    assert np.count_nonzero(b[26, :, OFFSET - 1] != (SEED + 26) % 48) == 0
    h = dict(plan[26], half=True)
    r, x0 = simulate(w, h)
    m, x1 = simulate(w, dict(h, audit=True))
    assert m == r and x1.shape == (32000, 44)
    np.testing.assert_array_equal(x0, x1[1::2, :26])
    assert np.count_nonzero(x1[:, 37:39]) == 100 and np.isfinite(x1[:, 39:]).all()
    a = b[0:1, 0:1].copy()
    a[..., M + 1 : M + 7] = 0
    for key in (1, 2, 3, 4, 5):
        c = a.copy()
        c[..., M + key] = 2.0
        assert road_score(a) > road_score(c)
    print(
        "1b: 40 banks, privileged isolation, 10 paired trajectories, pushes, reward OK"
    )


if __name__ == "__main__":
    check()
