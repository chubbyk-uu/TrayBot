"""同一原始手柄指令，检查航向、横移与偏航是否共用可执行参考。"""

import numpy as np
import v76_native as native
from itertools import product

from e6 import ROOT
from v76 import Actor
from v76y import BASE, SHAPED, TURN, variant
from v761_eval import simulate


def samples(weights, x):
    t = np.zeros_like(Actor(True).export())
    return tuple(np.asarray(v) for v in zip(*native.replay(weights, t, x), strict=True))


def heading():
    raw = np.load(BASE)
    shaped = variant(SHAPED)
    np.testing.assert_array_equal(raw, shaped[:-2])
    x = np.zeros((55, 26), "f")
    x[:, 0] = x[:, 2] = x[:, 24] = 1
    x[:, 4:6] = 8
    x[:25, 3] = 2
    x[:25, 1] = x[:25, 25] = np.linspace(0, 2, 25)
    x[25:, 1] = 0.12
    a = samples(raw, x)[0]
    y = samples(shaped, x)[0]
    assert a[24, 130] < -2 and a[-1, 131] < 0
    np.testing.assert_array_equal(y[:25, 130:132], 0)
    np.testing.assert_allclose(y[-1, 130] * 0.15, 0.12 * 30 * 0.02, atol=1e-7)
    assert y[-1, 131] > 0
    np.testing.assert_array_equal(a[:, 115], x[:, 3])
    np.testing.assert_array_equal(y[:, 115], x[:, 3])
    np.testing.assert_array_equal(y[:, 119], a[:, 119])
    for old, off in zip(samples(raw, x), samples(variant(0), x), strict=True):
        np.testing.assert_array_equal(old, off)
    for bad in (-1, 0.5, 256, np.nan):
        malformed = shaped.copy()
        malformed[-1] = bad
        with np.testing.assert_raises(RuntimeError):
            samples(malformed, x)


def stateful(weights):
    rng = np.random.default_rng(761008)
    x = rng.standard_normal((96, 26)).astype("f")
    x[:, 23] = 0
    x[61, 23] = 1
    x[:, 17:19] = 1
    z = x.copy()
    z[:, [1, 3, 9, 11, 12, 14, 16, 20, 22, 25]] *= -1
    z[:, 4:6] = x[:, [5, 4]]
    a = samples(weights, x)
    b = samples(weights, z)
    np.testing.assert_allclose(a[2], b[2] * [1, -1], atol=2e-5)
    np.testing.assert_allclose(a[4], b[4] * [1, -1], atol=2e-5)
    z = x.copy()
    z[:, 13:20] = 0
    without = samples(weights, z)
    after = samples(weights, x[61:])
    prefix = samples(weights, x[:30])
    for i in (0, 2, 4):
        np.testing.assert_array_equal(a[i], without[i])
        np.testing.assert_array_equal(a[i][61:], after[i])
        np.testing.assert_array_equal(a[i][:30], prefix[i])


def turn_slip():
    # Feed different encoder speeds at the same chassis speed. At high load
    # transfer only the origin of each increment should change.
    x = np.zeros((1, 26), "f")
    x[:, 0] = x[:, 2] = x[:, 24] = 1.9
    x[:, 1] = x[:, 3] = x[:, 25] = 2
    x[:, 4:6] = [14, 18]
    for w in (2., 1.5, 0.6):
        x[:, 1] = x[:, 3] = x[:, 25] = w
        _, _, mu, _, feed, goal = samples(variant(TURN), x)
        rate = x[:, 4:6].astype(float)
        rolling = x[0, 0].item() / 0.125 + np.array([-1, 1]) * 1.68 * w
        load = 2 * x[0, 0].item() * w * 0.36084620253164553 / (9.81 * 0.42)
        z = np.clip((load - 0.40) / 0.24, 0, 1)
        origin = rate + z**2 * (3 - 2 * z) * (rolling - rate)
        mix = np.array([[1, 1], [-1, 1]])
        step = np.tanh(0.5 * mu) + (origin - rate) @ mix.T / 24
        expected = rate + 12 * np.clip(step, -1, 1) @ mix
        np.testing.assert_allclose(goal[:, :2], np.clip(expected, -42, 42), atol=1e-6)
        np.testing.assert_allclose(feed, (goal[:, :2] - rate) @ mix.T / 24, atol=1e-7)


def pool_check(w):
    zero = np.zeros((48, 42, 2), "f")
    seed = 1560000000

    def pool():
        return native.ChassisPool(str(ROOT), seed)

    a = pool().rollout(3500, w, zero)
    p = pool()
    b = np.concatenate([p.rollout(3500, w, z) for z in np.split(zero, 2, axis=1)], 1)
    np.testing.assert_array_equal(a, b)
    assert np.any(a[..., 115] != a[..., 124])
    with np.testing.assert_raises(RuntimeError):
        p.rollout(3500, np.load(BASE), zero)


def closed_loop():
    cmd = np.zeros((900, 2))
    cmd[200:, 0] = -1.9
    cmd[600:, 1] = 2
    for half, mode in product((False, True), ("fixed_mass", "linear_density")):
        s = dict(kind="flat", seed=0, speed=1.2, sport=True, half=half, height=830, mode=mode)
        _, x = simulate(np.load(BASE), s, cmd)
        new, y = simulate(variant(SHAPED), s, cmd)
        assert new["end"] == "time" and x[6600, 24] < -0.25
        np.testing.assert_array_equal(x[:6000], y[:6000])
        np.testing.assert_array_equal(x[:, 8:10], y[: len(x), 8:10])
        assert abs(y[6600, 24]) < 0.15


if __name__ == "__main__":
    heading()
    turn_slip()
    for mask in (SHAPED, TURN):
        stateful(variant(mask))
        pool_check(variant(mask))
    closed_loop()
    print("V7.6 heading, mirror, causal observations, reset and pool OK")
