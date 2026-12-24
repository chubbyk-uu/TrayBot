"""V7.6-0 闭环前的策略、物理与 PPO 接口检查。"""

import json
from pathlib import Path

import numpy as np
import torch
import v76_native as native
from v76 import Actor, RoadTransition, clipped, joint_losses, reward

ROOT = Path(__file__).resolve().parents[1]


def replay(c, t, x):
    return tuple(
        np.array(a) for a in zip(*native.replay(c.export(), t.export(), x), strict=True)
    )


def observation_check(c, t):
    rng = np.random.default_rng(760000000)
    x = rng.normal(size=(120, 24)).astype("f")
    x[:, 4:6] *= 22
    x[:, 17:19] = x[:, 17:19] > 0
    x[:, 19] = 5000
    x[:, 23] = 0
    x[60, 23] = 1
    a, b, mc, mt, feed, goal = replay(c, t, x)
    error = []
    for m, state, truth in ((c, a, mc), (t, b, mt)):
        y = torch.tensor(state, dtype=torch.float)
        pred = m(y).detach()
        error.append(float((pred - torch.tensor(truth)).abs().max()))
        assert error[-1] < 2e-5
    # Independent mirror of physical samples, not just the exported permutation.
    u = x.copy()
    u[:, [1, 3, 9, 11, 12, 14, 16, 20, 22]] *= -1
    u[:, 4:6] = x[:, [5, 4]]
    ma, mb, _, _, _, mg = replay(c, t, u)
    for m, state, other in ((c, a, ma), (t, b, mb)):
        np.testing.assert_allclose(
            state[:, m.perm.numpy()] * m.sign.numpy(), other, atol=2e-6
        )
    np.testing.assert_allclose(mg, goal[:, [1, 0, 2, 3]] * [1, 1, 1, -1], atol=2e-5)
    for z, r in zip(replay(c, t, x[60:]), (a, b, mc, mt, feed, goal), strict=True):
        np.testing.assert_array_equal(z, r[60:])
    u = x.copy()
    u[:, 13:20] = 0
    ua, ub, um, _, _, ug = replay(c, t, u)
    assert not np.array_equal(ub, b)
    for l, r in ((ua, a), (um, mc), (ug[:, :2], goal[:, :2])):
        np.testing.assert_array_equal(l, r)
    assert (np.abs(goal[:, :2]) == 42).any()
    delta = goal[:, :2] - x[:, 4:6]
    np.testing.assert_allclose(feed, delta @ [[1, -1], [1, 1]] / 24, atol=1e-7)
    for k, lag in enumerate([0, 1, 2, 4, 7, 10]):
        np.testing.assert_allclose(
            b[10:60, 31 * k + 27 : 31 * k + 29], feed[10 - lag : 60 - lag], atol=1e-6
        )
    # Same motion in three frames of reference. Exclude initial command edges.
    stationary = []
    for v in (0.0, 1.0, 3.0):
        x = np.zeros((32, 24), "f")
        x[:, [0, 2]] = v
        x[:, 4:6] = v / 0.125
        # Zero network avoids a different first action from the start edge.
        stationary.append(replay(zero(), zero(True), x))
    for trial in stationary[1:]:
        for i in (0, 1):
            # Exclude parked flag (only zero command latches).
            parked = -7 if i == 0 else -1
            np.testing.assert_allclose(
                np.delete(trial[i][-1], parked),
                np.delete(stationary[0][i][-1], parked),
                atol=1e-6,
            )
    x[:10, 0] = 2.0
    x[10:] = 0.0
    x[-1, 6] = 0.04
    state = replay(c, t, x)[0]
    assert np.abs(state[9, -6:]).max() > 0.1
    np.testing.assert_array_equal(state[10:, -6:], 0.0)
    assert state[-1, -7] == 1 and state[-1, -11] > 0
    print("C++ / PyTorch max error", error)


def zero(tray=False):
    a = Actor(tray)
    with torch.no_grad():
        for p in a.net.parameters():
            p.zero_()
    return a


def probe(schedule, fixed, half=False, reuse=True, drop=0.0, c=None, t=None):
    spec = {"kind": "flat", "speed": 1.2, "seed": 760000000, "half": half, "drop": drop}
    w = zero().export() if c is None else c.export()
    deck = np.zeros(0, "f") if t is None else t.export()
    return native.probe(str(ROOT), json.dumps(spec), w, deck, schedule, fixed, reuse)


def clock_check(c, t):
    x = np.zeros((20, 6), "f")
    x[1:4, 4] = 0.12
    # Change hidden payload and friction. The same reset observation must
    # generate the same first targets before dynamics diverge.
    for fixed in (True, False):
        spec = {"kind": "flat", "speed": 1.2, "seed": 760000000}
        tray = np.zeros(0, "f") if fixed else t.export()

        def initial(extra, spec=spec, tray=tray, fixed=fixed):
            return native.probe(
                str(ROOT), json.dumps(spec | extra), c.export(), tray, x, fixed, True
            )[0]

        normal = initial({})
        changed = initial({"challenge": {"payload_kg": 1.5, "wheel_mu": 0.25}})
        np.testing.assert_allclose(normal[:20, 1:5], changed[:20, 1:5], atol=2e-6)
        assert np.max(abs(normal[:20, 13:23] - changed[:20, 13:23])) > 1e-6
    for half in (False, True):
        k = 1 + half
        for fixed in (True, False):
            a, end = probe(x, fixed, half)
            assert end == "time" and len(a) == 400 * k
            assert not a[: 5 * k, 27].any() and a[5 * k, 27]
            np.testing.assert_array_equal(a, probe(x, fixed, half, False)[0])
            np.testing.assert_array_equal(
                a[:, 1:5], a[:: 20 * k, 1:5].repeat(20 * k, 0)
            )
            np.testing.assert_array_equal(a[:, 5:9], a[:: 2 * k, 5:9].repeat(2 * k, 0))
            np.testing.assert_array_equal(a[:, 9:13], a[::k, 9:13].repeat(k, 0))
            assert (np.abs(a[:, 9:13]) <= [8, 8, 4, 4]).all()
            assert np.max(abs(a[:, 19])) > 0.001 and np.max(abs(a[:, 13])) > 0.01
            if fixed:
                assert np.max(abs(a[:, 23:25])) < 1e-10
                full = probe(x, True, half, c=c)[0]
                lost = probe(x, True, half, drop=1.0, c=c)[0]
                np.testing.assert_array_equal(
                    np.delete(full, 27, 1), np.delete(lost, 27, 1)
                )
            else:
                assert np.max(a[:, 23]) > 0.001
                dual = probe(x, False, half, c=c, t=t)[0]
                np.testing.assert_array_equal(dual, probe(x, False, half, c=c, t=t)[0])
                assert np.max(abs(dual[:, 3:5])) > 0


def training_check():
    advantage = torch.tensor([1.0, -1.0], requires_grad=True)
    old = torch.zeros(2)
    # Product of these ratios would be 1 for both samples. Individual clips differ.
    c, _ = clipped(torch.tensor([2.0, 0.5]).log(), old, advantage)
    t, _ = clipped(torch.tensor([0.5, 2.0]).log(), old, advantage)
    np.testing.assert_allclose([c.item(), t.item()], [-0.2, 0.75], atol=1e-6)
    actors = (Actor(), Actor(True))
    data = []
    for actor in actors:
        x = torch.randn(2, actor.perm.numel(), requires_grad=True)
        dist = actor.distribution(x)
        u = dist.sample()
        data.append((x, u, dist.log_prob(u)))
    terms = joint_losses(*actors, data, advantage)
    assert all(float(kl) == 0 for _, kl in terms)
    terms[1][0].backward()
    assert not any(p.grad is not None for p in actors[0].parameters())
    assert any(p.grad is not None for p in actors[1].parameters())
    assert advantage.grad is None and all(obs.grad is None for obs, _, _ in data)
    for actor in actors:
        opt = torch.optim.Adam(actor.parameters(), lr=3e-4)
        road = RoadTransition(3e-4)
        for i in range(51):
            assert road.prepare(i, actor, opt) == (i >= 50)
            assert all(p.requires_grad == (i >= 50) for p in actor.parameters())
        assert abs(opt.param_groups[0]["lr"] - 1e-4) < 1e-12
    args = dict.fromkeys(
        (
            "speed_error",
            "yaw_error",
            "path_error",
            "lean",
            "drift",
            "saturation",
            "slew",
            "failure",
        ),
        torch.zeros(1),
    )
    args.update(parked=1.0, dt=0.02)
    for key in (
        "speed_error",
        "yaw_error",
        "path_error",
        "lean",
        "drift",
        "saturation",
        "slew",
        "failure",
        "ball",
        "outward",
        "swing",
    ):
        if key == "ball":
            args.update(
                ball=torch.zeros(1),
                outward=torch.zeros(1),
                swing=torch.zeros(1),
                settled=1.0,
            )
        x = (
            torch.tensor([0.0, 0.035, 0.070, 0.110])
            if key != "failure"
            else torch.tensor([0.0, 1.0])
        )
        scores = reward(**(args | {key: x}))
        assert (scores.diff() < 0).all(), key
        if key == "failure":
            assert scores[-1] < 0
    print("independent PPO clips, shared advantage, warmup, reward directions OK")


if __name__ == "__main__":
    torch.manual_seed(760000000)
    c, t = Actor(), Actor(True)
    observation_check(c, t)
    clock_check(c, t)
    training_check()
