"""Interface, time alignment, hidden state, curriculum, and cost invariants for V7.3."""

import numpy as np
import torch
import v71_native as native
from v7 import init, logprob
from v72 import D, M, S
from v73 import Agent, evaluate, lanes, pool, reward


def check():
    seed = 370100000
    init(seed)
    agent = Agent(device="cpu")
    actor = agent.actor
    assert (D, S) == (164, 200)
    x = torch.randn(24, S)
    a = x[:, :D]
    torch.testing.assert_close(actor(a[:, actor.perm] * actor.sign), actor(a) * actor.flip)
    mean = actor(a).detach()
    value = agent.critic(x).detach()
    x[:, D:] += 1.0
    assert torch.equal(mean, actor(a)) and not torch.equal(value, agent.critic(x))
    # Each wheel uses its own sample, including when only the other encoder races.
    for speed in [0.0, 8.0, 24.0, -24.0]:
        for sign in [1.0, -1.0]:
            goal = native.target73([sign * 2, 0, 0, 0], [speed, speed])
            assert sign * (goal[0] - speed) > 8 and goal[0] == goal[1]
            assert native.target73([0, 0, 0, 0], [sign * 45.0, speed])[:2] == [sign * 42, speed]
    t = native.target73([0.2, 0.5, 0.12, 0.14], [38.0, -15.0])
    np.testing.assert_allclose(
        native.target73([0.2, -0.5, 0.12, -0.14], [-15.0, 38.0]), [t[1], t[0], t[2], -t[3]]
    )
    for sign in [1.0, -1.0]:
        for angle in sign * np.deg2rad([22.9, 25, 30, 35, 42]):
            encoded = native.pose73(angle, angle, sign * 4.5)
            np.testing.assert_allclose(
                [encoded[0], encoded[22], encoded[1]], [angle / 0.15, angle / 0.15, sign * 4.5]
            )
        angle = sign * np.deg2rad(18)
        assert (
            native.risk73(angle, -sign * 0.3, abs(angle))
            == 0
            < native.risk73(angle, sign * 0.3, abs(angle))
        )
    w = actor.export()
    specs = lanes(2, seed)
    assert len({(s["height"], s["mode"]) for s in specs}) == 10
    noise = np.zeros((24, 32, 4), "f")
    noise[:, 0] = [0.05, -0.1, 0.04, 0.01]
    specs[0] = {"kind": "flat", "speed": 1.2, "task": 3, "seed": 0}
    specs[1] = dict(specs[0], challenge={"wheel_mu": 0.3, "payload_kg": 0.2})
    specs[2] = dict(specs[0], drop=1.0)
    b = pool(specs).rollout(w, noise, 2, 1.0, 16, False)
    np.testing.assert_array_equal(b, pool(specs, False).rollout(w, noise, 2, 1.0, 16, False))
    np.testing.assert_array_equal(b[0, 0, :D], b[1, 0, :D])
    assert b[0, 0, D + 12] != b[1, 0, D + 12]
    np.testing.assert_array_equal(b[0, 0, 2 * S : M], b[1, 0, 2 * S : M])
    assert b[0, 1, 163] == 0 and b[2, 1, 163] > 0
    assert (b[:, 0, 24:150:25] == 0).all() and (b[:, 16, 18:22] == 0).all()
    assert (b[:, 15, M + 1] == 1).all()
    np.testing.assert_array_equal(b[:, 0, S : 2 * S], b[:, 1, :S])
    r = torch.from_numpy(b.reshape(-1, b.shape[-1]))
    mu = actor(r[:, :D])
    old, raw = r[:, 2 * S : M].chunk(2, dim=1)
    torch.testing.assert_close(mu, old, rtol=0, atol=2e-5)
    torch.testing.assert_close((raw * 0.5).tanh(), r[:, S + 18 : S + 22], rtol=0, atol=2e-6)
    std = actor.log_std.exp()
    ratio = (logprob(mu, raw, std) - logprob(old, raw, std)).exp()
    torch.testing.assert_close(ratio, torch.ones_like(ratio), rtol=0, atol=2e-5)
    runs = pool(lanes(2, seed)).rollout(w, np.zeros((24, 16 * 60, 4), "f"), 2, 1.0, 16, False)
    starts = runs[:, ::16]
    for k in range(24):
        assert set(starts[k, :, M + 21]) == {0, 1, 2, 3}
    assert (starts[..., 150] == 0).all()
    assert not starts[..., 159][starts[..., M + 21] != 0].any()
    assert set(starts[..., 159][starts[..., M + 21] == 0]) == {0, 0.25}
    assert starts[..., 7].min() < 0 < starts[..., 7].max()
    assert np.all(starts[..., 7][starts[..., M + 21] != 0] == 0)
    source = pool(specs).rollout(w, np.zeros_like(noise), 2, 1.0, 16, False)
    for half in (False, True):
        _, tr = evaluate([dict(specs[0], ms=320, half=half)], w)
        t = tr[0]
        size = 20 * (1 + half)
        if not half:
            np.testing.assert_allclose(t[19::20, 3], source[0, :16, M + 14], atol=1e-7)
        assert (t[:, 18:22].reshape(-1, size, 4) == t[::size, None, 18:22]).all()
        _, tilt = evaluate([dict(specs[0], test="stand", tilt=30, ms=60, half=half)], w)
        assert tilt[0, 0, 2] > 29
    q = np.zeros((1, 1, M + 24), "f")
    q[..., M] = 0.02
    best = reward(q).item()
    assert 1.5 < best < 2.5
    for j in (4, 5, 6, 13, 18, 20):
        u = q.copy()
        u[..., M + j] = 0.01
        assert reward(u).item() < best
    q[..., 152] = 0.3
    u = q.copy()
    u[..., M + 13] = 0.1
    np.testing.assert_array_equal(reward(q), reward(u))
    q[..., M + 1] = 2
    assert reward(q).item() < -8
    print("PASS V7.3 sampled targets, reset, crossed tasks, parity, mirror, isolation, return directions")


if __name__ == "__main__":
    check()
