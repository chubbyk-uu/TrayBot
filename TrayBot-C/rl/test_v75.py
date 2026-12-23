"""Independent ZYX kinematics and closed-loop servo timing checks."""

import numpy as np
import v71_native as native
from v7 import init
from v74 import M, WORLD, agent, engine


def solve(cmd, y, p, r, dy, dp, dr):
    sy, sp, sr = np.sin(np.array([y, p, r]) / 2)
    cy, cp, cr = np.cos(np.array([y, p, r]) / 2)
    q = [
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        cy * sp * cr + sy * cp * sr,
        sy * cp * cr - cy * sp * sr,
    ]
    gyro = [
        dr - dy * np.sin(p),
        dp * np.cos(r) + dy * np.cos(p) * np.sin(r),
        dy * np.cos(p) * np.cos(r) - dp * np.sin(r),
    ]
    g, rate = native.resolve75([2.0, -3.0, *cmd], p, q, gyro)
    assert g[:2] == [2.0, -3.0]
    return np.array(g[2:]), np.array(rate)


def rot(p, r):
    a, b = np.cos([p, r])
    s, t = np.sin([p, r])
    return np.array([[a, s * t, s * b], [0.0, b, -t], [-s, a * t, a * b]])


def check():
    rng = np.random.default_rng(475000000)
    for _ in range(400):
        pos = rng.uniform([-3, -0.25, -0.18], [3, 0.25, 0.18])
        speed = rng.uniform(-2, 2, 3)
        cmd = rng.uniform(-0.15, 0.15, 2)
        joint, rate = solve(cmd, *pos, *speed)
        deck = rot(*pos[1:]) @ rot(*joint)
        np.testing.assert_allclose(deck[:, 2], rot(*cmd)[:, 2], atol=2e-14)
        eps = 1e-6
        plus, minus = [solve(cmd, *(pos + t * speed), *speed)[0] for t in (eps, -eps)]
        np.testing.assert_allclose(rate, (plus - minus) / (2 * eps), atol=2e-9)
        flip = np.array([1, -1])
        mirror = np.array([-1, 1, -1])
        a, b = solve(flip * cmd, *(mirror * pos), *(mirror * speed))
        np.testing.assert_allclose([a, b], [flip * joint, flip * rate], atol=1e-12)
    a, b = solve([0, 0], 1.0, 0.26, 0.0, 1.4, 0.8, 0.0)
    np.testing.assert_allclose([a, b], [[-0.26, 0.0], [-0.8, 0.0]], atol=1e-12)
    a, b = solve([-0.35, 0], 0.7, 0.35, 0, 1.0, 1.0, 0)
    assert a[0] == -0.48 and b[0] == 0
    init(475000000)
    plain = agent(WORLD, device="cpu")
    w = plain.actor.export()
    wide = agent(WORLD, w, device="cpu", wide=True)
    np.testing.assert_array_equal(w, wide.actor.export())
    # Compare actual PPO reward functions, including partial terminal intervals.
    mm = np.arange(111)
    b = np.zeros((1, len(mm), M + 28), dtype="f")
    b[..., M + 2] = (mm / 1000) ** 2
    d = np.maximum(mm - 35, 0) / 60
    for dt in [0.02, 0.01]:
        b[..., M] = dt
        cost = (plain.reward_fn(b) - wide.reward_fn(b))[0]
        np.testing.assert_array_equal(cost[:36], 0)
        np.testing.assert_allclose(cost, 0.14 * d * d / (1 + d * d) * dt / 0.02, atol=2e-7)
        assert (np.diff(cost[35:]) > 0).all()
        assert (np.diff(wide.reward_fn(b)[0, 35:]) < 0).all()

    for half in (False, True):
        spec = {
            "kind": "flat",
            "test": "stand",
            "tilt": 2.0,
            "speed": 1.2,
            "half": half,
            "ms": 200,
            "seed": 475000000,
        }
        for mode in [3, WORLD]:
            evaluate = engine(mode)
            rows, data = evaluate([spec], w)
            logs, trace = evaluate([dict(spec, servo_trace=True)], w)
            n = rows[0]["counts"]["physics"]
            assert n == 200 * (1 + half) and logs[0]["counts"] == rows[0]["counts"]
            np.testing.assert_array_equal(data[0, :n], trace[0, :n, :32])
            t = trace[0, :n]
            for columns, ms in [(slice(32, 34), 20), (slice(20, 22), 2)]:
                period = ms * (1 + half)
                np.testing.assert_array_equal(t[:, columns], t[::period, columns].repeat(period, 0))
            if mode == 3:
                np.testing.assert_array_equal(t[:, 20:22], t[:, 32:34])
                assert not t[:, 34:36].any()
            else:
                assert np.max(abs(t[:, 20] - t[:, 32])) > 0.01
    print("400 inverse, rate and mirror checks, clamp, trace and both clocks OK")


if __name__ == "__main__":
    check()
