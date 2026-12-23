"""冷启动历史、输出坐标、PPO 概率、特权隔离、训练和部署同轨。"""

import numpy as np
import torch
from v7 import gae, init, logprob
from v72 import Agent, D, M, S, drift_score, evaluate, lanes, pool, reward


def check():
    init(321000000)
    agent = Agent(device="cpu")
    net = agent.actor
    assert D == 164 and S == 200 and net.log_std.numel() == 4
    a = torch.randn(30, S)
    x = a[:, :D]
    torch.testing.assert_close(net(x[:, net.perm] * net.sign), net(x) * net.flip)
    y = net(x).detach()
    value = agent.critic(a).detach()
    a[:, D:] += 1
    assert torch.equal(y, net(x)) and not torch.equal(value, agent.critic(a))
    specs = lanes(1, 321000000)
    assert len({(c["height"], c["mode"]) for c in specs}) == 10
    specs[0] = {"kind": "flat", "task": 3, "seed": 0, "speed": 1.2}
    specs[1] = dict(specs[0], challenge={"payload_kg": 1.0, "wheel_mu": 0.22})
    specs[2] = dict(specs[0], drop=1.0)
    noise = np.zeros((24, 32, 4), "f")
    noise[3:, 0] = [0.06, 0.12, -0.01, 0.02]
    w = net.export()

    def draw(reuse):
        return pool(specs, reuse).rollout(w, noise, 1, 0.4, 16, False)

    b = draw(True)
    np.testing.assert_array_equal(b, draw(False))
    starts = pool(lanes(2, 321000000)).rollout(w, np.zeros_like(noise), 2, 0.4, 16, False)
    assert np.all(starts[:, 0, 159] == 0) and np.all(starts[5:, 16, 159] == 0)
    assert np.all(starts[:5, 16, 159] > 0) and np.all(starts[:5, 16, 150] == 0)
    assert np.all(b[:, 16, 159] == 0)
    assert np.all(b[:, 0, 24:150:25] == 0) and np.all(b[:, 0, 163] > 0)
    assert b[0, 1, 163] == 0 and b[2, 1, 163] > 0
    assert abs(b[0, 1, 24]) > 1e-5 and b[0, 1, 49] == 0
    np.testing.assert_array_equal(b[0, 0, :D], b[1, 0, :D])
    assert b[0, 0, D + 12] != b[1, 0, D + 12]
    np.testing.assert_array_equal(b[0, 0, 2 * S : M], b[1, 0, 2 * S : M])
    assert (
        np.all(b[:, 15, M + 1] == 1) and np.all(b[:, 16, 18:22] == 0) and np.allclose(b[:, 16, 162], 0.10)
    )
    np.testing.assert_array_equal(b[:, 1, :S], b[:, 0, S : 2 * S])
    states = torch.from_numpy(b.reshape(-1, b.shape[-1]))
    mu = net(states[:, :D])
    raw = states[:, 2 * S + 4 : M]
    std = net.log_std.exp()
    torch.testing.assert_close(mu, states[:, 2 * S : 2 * S + 4], atol=2e-5, rtol=0)
    ratio = (logprob(mu, raw, std) - logprob(states[:, 2 * S : 2 * S + 4], raw, std)).exp()
    torch.testing.assert_close(ratio, torch.ones_like(ratio), rtol=0, atol=2e-5)
    next_action = raw.clone()
    next_action[:, 0] = raw[:, 0] - raw[:, 1]
    next_action[:, 1] = raw[:, 0] + raw[:, 1]
    torch.testing.assert_close((0.5 * next_action).tanh(), states[:, S + 18 : S + 22], rtol=0, atol=2e-6)
    adv, _ = gae(np.zeros((1, 3)), np.array([[1, 2, 1]]), np.ones((1, 3)), np.full((1, 3), 2.0))
    np.testing.assert_allclose(adv, [[0.98, -1, 0.98]])
    rows, z = evaluate([dict(specs[0], ms=320)], w)
    assert rows[0]["end"] == "time"
    # Thirty-two channels, sampled after integration. Actor decisions are every 20 ms.
    np.testing.assert_allclose(z[0, 19::20, 3], b[0, :16, M + 14], atol=1e-7)
    assert abs(z[0, 0, 11]) < 1e-6 and z[0, 0, 14] == 0 and z[0, 2, 14] > 0 and z[0, 2, 11] > 5
    assert abs(z[0, 0, 18]) < 0.1 and np.all(z[0, :20, 18] == z[0, 0, 18])
    q = np.zeros((1, 31, M + 20), "f")
    q[..., M] = 0.02
    q[..., 159] = 0.25
    assert 1.5 < reward(q).max() < 2.5
    for k in [5, 6, 12, 18]:
        r = q.copy()
        r[0, :, M + k] = np.arange(31) * ({5: 0.1, 18: 0.005}.get(k, 0.02))
        assert np.all(np.diff(reward(r)) < 0)
    q[..., M + 13] = 0.25
    assert reward(q).min() > 2.0
    assert np.all(np.diff(drift_score(np.arange(20) * 0.01)) < 0)
    q[..., M + 1] = 2
    assert reward(q).max() < 0
    print("PASS V7.2 mirror, rollout, reset, deployment, costs and PPO")


if __name__ == "__main__":
    check()
