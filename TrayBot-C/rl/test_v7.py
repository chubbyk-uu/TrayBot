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


def test_driving():
    from v7 import ROOT, GAINS
    from v7_train import reward_drive
    from v7_dev import sample, flat
    from v7_migrate import migrate

    init(180000000)
    actor = Policy(cruise=True, dynamic=True, skip=True)
    actor.skip.data.normal_(0, 0.1)
    actor.branch.data.normal_(0, 0.05)
    p = native.Pool(str(ROOT), 24, 180000000, False, True, True, GAINS)
    p.driving(str(ROOT))
    b = p.rollout(actor.flat(), False, np.zeros((24, 125, 4), "f"), np.zeros((24, 7), "f"), 800, 1.0, False)
    assert np.all(b[:6, :, 152:154] == 0)
    assert np.any(b[6:18, :, 152]) and np.any(b[18:, :, 153])
    t = torch.tensor(b.reshape(-1, b.shape[-1]))
    mu = actor(t[:, :D])
    assert (mu - t[:, 2 * S : 2 * S + 4]).abs().max() < 2e-5
    assert torch.allclose(actor(t[:, actor.perm] * actor.sign), mu[:, [1, 0, 2, 3]] * actor.flip, atol=2e-6)
    p2 = native.Pool(str(ROOT), 24, 180000000, False, True, True, GAINS)
    p2.driving(str(ROOT))
    p2.changing()
    z = p2.rollout(
        np.tile(actor.flat(), (24, 1)),
        False,
        np.zeros((24, 150, 4), "f"),
        np.zeros((24, 7), "f"),
        800,
        1.0,
        False,
    )
    assert np.array_equal(z[::2, :, :-1], z[1::2, :, :-1])
    a = np.zeros_like(b)
    a[:, :, 2 * S + 8] = 0.02
    for idx in [1, 2, 5, 6, 7, 8, 18]:
        q = a.copy()
        q[:, :, 2 * S + 8 + idx] = 2
        assert (reward_drive(q) < reward_drive(a)).all()
    r, x, _ = sample(flat()[:1], ("v7", 50, migrate()))
    assert x.shape == (1, 16000, 22) and r[0]["valid"]
    print("V7 drive observations, mirroring, absolute action, native scoring and reward passed")


def test_terrain():
    from e6_report import window, match
    from v7_dev import sample
    from v7_terrain import configure
    from v7 import GAINS, ROOT, N

    p = native.Pool(str(ROOT), N, 236000000, False, True, True, GAINS)
    p.driving(str(ROOT))
    roads = configure(p, 236000004, 1)
    w = np.load(ROOT / "reference/rl-v7/phase-b/actor.npy")
    data = p.rollout(w, False, np.zeros((N, 400, 4), "f"), np.zeros((N, 7), "f"), 800, 1, False)
    stats, x, _ = sample(roads, ("v7", 50, w))
    for i, c in enumerate(roads):
        s = c["spec"]
        assert np.allclose(
            data[i + 4, 0, 157:159], [(s["height_mm"] - 830) / 200, s["mode"] == "linear_density"]
        )
        r = stats[i]
        r["arm"] = "v7"
        n = r["counts"]["physics"]
        match(r, window(r, x[i, :n], 1))
        k = min(n // 20, 400)
        # Same trajectory through entry and impact, before each lane's auto-reset.
        m = data[i + 4, :k, 2 * S + 8 :]
        assert np.allclose(x[i, 19 : k * 20 : 20, 11:13], m[:, 14:16], atol=1e-6)
        assert np.allclose(x[i, : k * 20, 0].reshape(k, 20).max(1), m[:, 3] * 1000, atol=1e-5)
    print("V7 training and deployment agree across terrain, loads, delays and heights")


if __name__ == "__main__":
    test_reward()
    test_rollout()
    test_driving()
    test_terrain()
