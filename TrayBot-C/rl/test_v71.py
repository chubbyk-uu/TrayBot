"""V7.1 接口、特权隔离、时间截断与奖励方向。附同噪声下的短程探索标定。"""

from pathlib import Path
import sys
import time
import numpy as np
import torch
from e6 import write
from v7 import init, gae, logprob
from v71 import Actor, Agent, pool, reward, tracking, D, S, M, FLOOR
from v7_dev import sample
from v7_terrain import terrain
from e6 import normalize

SEED = 281000000


def flat():
    return [
        dict(seed=SEED + i, speed=1.2, kind="flat", task=0 if i < 12 else 1 if i < 20 else 2)
        for i in range(24)
    ]


def check():
    init(SEED)
    agent = Agent(device="cpu")
    net = agent.actor
    x = torch.randn(100, D)
    assert D == 160 and S == 196 and net.flat().size == 74628
    torch.testing.assert_close(net(x[:, net.perm] * net.sign), net(x)[:, net.swap] * net.flip)
    state = torch.randn(100, S)
    y = net(state[:, :D]).detach()
    v = agent.critic(state).detach()
    state[:, D:] += 10
    assert torch.equal(y, net(state[:, :D])) and not torch.equal(v, agent.critic(state))
    # Actual critic-only perturbation leaves the first native action unchanged.
    specs = flat()
    specs[0] = dict(seed=SEED, speed=1.2, kind="flat", task=3)
    specs[1] = dict(specs[0], challenge=dict(wheel_mu=0.26, payload_kg=2.0, push_x_Ns=4.0))
    specs[2] = dict(specs[0], kind="step", start=0.49, length=0.25, side="left")
    specs[3] = dict(specs[0], kind="uphill", start=0.3)
    noise = np.zeros((24, 64, 4), "f")

    def run(reuse):
        return pool(specs, reuse).rollout(net.export(), noise, 1, 0.5, 17, False)

    b = run(True)
    np.testing.assert_array_equal(b, run(False))
    np.testing.assert_equal(b[0, 0, :D], b[1, 0, :D])
    np.testing.assert_equal(b[0, 0, 2 * S : M], b[1, 0, 2 * S : M])
    np.testing.assert_allclose(b[1, 0, D + 12 : D + 15], [0.26, 0.5, 0.8])
    assert b[2, 0, D + 24] > 0 and b[2, 0, D + 32] == 0
    assert b[3, 0, D + 25] > 0 and b[3, 0, D + 33] > 0
    assert np.all(b[:, 16, M + 1] == 1) and np.all(b[:, 16, S : 2 * S].any(-1))
    assert np.all(b[:, 17, 18:22] == 0)
    np.testing.assert_array_equal(b[:, 0, S : 2 * S], b[:, 1, :S])
    a = torch.from_numpy(b.reshape(-1, b.shape[-1]))
    pred = net(a[:, :D])
    torch.testing.assert_close(pred, a[:, 2 * S : 2 * S + 4], rtol=0, atol=2e-5)
    torch.testing.assert_close((pred * 0.5).tanh(), a[:, S + 18 : S + 22], rtol=0, atol=2e-5)
    ratio = (
        logprob(pred, a[:, 2 * S + 4 : M], net.std())
        - logprob(a[:, 2 * S : 2 * S + 4], a[:, 2 * S + 4 : M], net.std())
    ).exp()
    torch.testing.assert_close(ratio, torch.ones_like(ratio))
    adv, _ = gae(np.zeros((1, 3)), np.array([[1, 2, 1]]), np.ones((1, 3)), np.full((1, 3), 2.0))
    np.testing.assert_allclose(adv, [[0.98, -1, 0.98]])
    # Check exact handling of the same raw command on a new trajectory in both paths.
    cases = terrain(SEED + 24, 0.4)
    specs = [dict(normalize(c), task=3) for c in cases] + flat()[14:]
    b = pool(specs).rollout(net.export(), np.zeros((24, 300, 4), "f"), 1, 0.5, 800, False)
    rows, _, _ = sample(cases, ("v71", 50, net.export()))
    for q, r in zip(b, rows):
        k = np.flatnonzero(q[:, M + 1])
        assert len(k)
        if len(k):
            assert abs(q[: k[0] + 1, M].sum() - r["counts"]["physics"] * 0.001) < 1e-5
            np.testing.assert_allclose(q[: k[0] + 1, M + 3].max() * 1000, r["ball_peak_mm"], atol=1e-4)
    # Vary each cost in isolation, including the high-speed tail.
    probe = np.zeros((1, 31, M + 20), "f")
    probe[..., M] = 0.02
    for j in (2, 4, 5, 6, 7, 8, 9, 11, 18, 150 - M):
        a = probe.copy()
        a[0, :, M + j] = np.linspace(0, 0.05, 31)
        assert reward(a)[0, 0] > reward(a)[0, -1]
    probe[0, :, M + 5] = np.arange(31) * 0.1
    assert np.all(np.diff(reward(probe)) < 0) and tracking(3 - 0.1) - tracking(3) > 0.02
    assert reward(probe).min() > 0
    probe[..., M + 1] = 2
    assert reward(probe).max() < 0
    print("PASS 160/196, mirror, native agreement, privilege isolation, reuse, reset, GAE, reward")


def scan(out):
    out.mkdir()
    init(SEED)
    rng = np.random.default_rng(SEED)
    net = Actor()
    z = rng.standard_normal((24, 512, 4), dtype="f")
    p = flat()
    rows = []
    for w, g in [
        (0.0, 0.0),
        (FLOOR[0], FLOOR[1]),
        (0.01, 0.005),
        (0.08, 0.03),
        (0.10, 0.04),
        (0.12, 0.06),
        (0.15, 0.08),
        (0.6, 0.6),
    ]:
        noise = z * np.array([w, w, g, g], "f")
        b = pool(p).rollout(net.export(), noise, 1, 0.5, 500, False)
        m = b[..., M:]
        for label, s in [("stand", slice(0, 12)), ("drive", slice(12, 24))]:
            k = m[s, :, 1] > 0
            first = np.where(k.any(1), k.argmax(1) + 1, k.shape[1])
            a = b[s, 0, 2 * S + 4 : M]
            rows.append(
                dict(
                    group=label,
                    wheel=w,
                    gimbal=g,
                    first_seconds=np.mean(first) * 0.02,
                    ends=k.sum(),
                    sat=m[s, :, 11].mean(),
                    first_wheel_sat=(np.abs(36 * np.tanh(a[:, :2] * 0.5)) >= 8).mean(),
                    wheel_rms=np.sqrt(np.mean((36 * np.tanh(noise[s, :, :2] * 0.5)) ** 2)),
                    angle_deg=np.rad2deg(np.sqrt(np.mean((0.48 * np.tanh(noise[s, :, 2:] * 0.5)) ** 2))),
                )
            )
    write(out / "noise.tsv", rows)
    write(
        out / "tracking.tsv",
        [
            dict(
                error=i / 10, score=tracking(i / 10), gain_per_01=tracking(i / 10 - 0.1) - tracking(i / 10)
            )
            for i in range(1, 31)
        ],
    )
    agent = Agent()
    data = pool(p)
    for i in range(12):
        noise = rng.standard_normal((24, 128, 4), dtype="f") * agent.actor.std().detach().cpu().numpy()
        b = data.rollout(agent.actor.export(), noise, 1, 0.5, 500, False)
        stat = agent.update(b, i / 12)
        if i == 1:
            start = time.monotonic()
    print("24 lanes + graph steps/s", 30720 / (time.monotonic() - start), stat)


if __name__ == "__main__":
    check()
    if len(sys.argv) > 1:
        scan(Path(sys.argv[1]))
