"""V7-0 接口与奖励校验。"""

import numpy as np
import torch
from v7 import D, S, init, pool, Policy, native, logprob, gae, reward
from v7_calibrate import trial


def test_reward():
    a = np.zeros((1, 100, 20), "f")
    a[:, :, 0] = 0.02
    r = reward(a)
    for k in [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]:
        b = a.copy()
        b[:, :, k] = 1
        assert (reward(b) < r).all(), k
    assert (reward(a, np.full((1, 100), 0.2)) < r).all()
    b = a.copy()
    b[:, :, 8:12] = 1
    assert (reward(b) > 0).all()
    b[:, 40, 1] = 2
    assert reward(b)[:, :41].sum() < r.sum()
    a[:, :, 0] = 0.01
    assert np.allclose(reward(a) * 2, r)
    v = np.array([[2.0, 3.0, 4.0]])
    end = np.array([[1, 4, 0]])
    adv, _ = gae(np.ones_like(v), end, v, v + 1)
    assert np.allclose(adv, [[1 + 0.99 * 3 - 2, -2, 1 + 0.99 * 5 - 4]])
    actor = Policy()
    raw = torch.randn(8, 4)
    mu = torch.randn_like(raw)
    sigma = actor.std()
    d = torch.distributions.Normal(mu, sigma)
    assert torch.allclose(
        logprob(mu, raw, sigma) - logprob(mu + 0.1, raw, sigma),
        (d.log_prob(raw) - torch.distributions.Normal(mu + 0.1, sigma).log_prob(raw)).sum(-1),
        atol=1e-5,
    )
    assert sigma[0] == sigma[1] and sigma.requires_grad


def test_rollout():
    init()
    native.memory_test()
    model = Policy()
    cases = np.zeros((2, 7), "f")
    noise = np.random.default_rng(7).normal(0, 0.5, (2, 64, 4)).astype("f")
    for half in [False, True]:

        def run(reuse):
            return pool(2, True, half, reuse).rollout(model.flat(), False, noise, cases, 17, 1, True)

        a = run(True)
        assert np.array_equal(a[:, :, :-1], run(False)[:, :, :-1])
        assert np.array_equal(a[:, :, :-1], run(True)[:, :, :-1])
        assert (a[:, :, 2 * S + 8] > 0).all()
        assert np.all(a[:, 16, 2 * S + 9] == 1)
        assert not np.array_equal(a[:, 16, S : S + D], a[:, 17, :D])
        assert np.array_equal(a[:, 0, S : 2 * S], a[:, 1, :S])
        assert np.allclose(
            a[:, 1, 18:22],
            np.tanh(a[:, 0, 2 * S + 4 : 2 * S + 8] * ([1.76 / 36] * 2 + [0.0308 / 0.48] * 2)),
        )
        assert np.all(a[:, 17, 18:22] == 0)
        t = torch.tensor(a.reshape(-1, a.shape[-1]))
        y = model(t[:, :D])
        assert torch.max(abs(y - t[:, 2 * S : 2 * S + 4])) < 2e-5
        t[:, D:S] = 1e6
        assert torch.equal(model(t[:, :D]), y)
        assert torch.allclose(model(t[:, model.perm] * model.sign), y[:, [1, 0, 2, 3]] * model.flip)
        assert torch.allclose(t[:, D + 12 : D + 12 + 4], t[:, S : S + 4])
    # A cut between batches may not reset memory, random sequence or actuator state.
    p = pool(2)
    cut = np.concatenate(
        [
            p.rollout(model.flat(), False, chunk, cases, 17, 1, True)
            for chunk in (noise[:, :9], noise[:, 9:])
        ],
        axis=1,
    )
    full = pool(2).rollout(model.flat(), False, noise, cases, 17, 1, True)
    assert np.array_equal(cut[:, :, :-1], full[:, :, :-1])
    # A constant gimbal offset produces physical rim contact. Only training may continue.
    tilt = np.zeros((2, 110, 4), "f")
    tilt[:, :, 3] = 8
    zero = np.zeros_like(model.flat())
    loose = pool(2).rollout(zero, False, tilt, cases, 110, 0, True)
    strict = pool(2).rollout(zero, False, tilt, cases, 110, 0, False)
    assert np.any((loose[:, :, 2 * S + 18] > 0) & (loose[:, :, 2 * S + 9] == 0))
    assert np.any(strict[:, :, 2 * S + 9] == 4)
    for sign in [-1, 1]:
        x, _, _ = trial((1, 32, 0.9), goal=[sign * 35, sign * 35, 0, 0], n=2, v=3)
        assert np.allclose(x[0, 8:10], sign * 8) and np.allclose(x[0, 12:14], sign * 8)
    trial((1, 32, 0.9), goal=[1, -2, 0.05, -0.04], n=100)
    print("V7 servo, memory, symmetry, auto-reset, sampling and reward passed")


if __name__ == "__main__":
    test_reward()
    test_rollout()
