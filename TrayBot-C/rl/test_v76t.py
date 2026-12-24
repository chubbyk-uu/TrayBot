import numpy as np
import v76_native as native
import v76v
import v76w
from v76 import Actor
from v76t import BASE, drive, extend, side
from v76u import expand, project
from v761_eval import simulate
from v761b_eval import roads


def check(extra=None):
    w = np.load(BASE.parent / "actor.npy")
    v = extend(w)
    if extra:
        grow, perturb = extra
        v = grow(v)
    for n, s in roads()[3:5]:
        a, x = simulate(w, s)
        b, y = simulate(v, s)
        np.testing.assert_array_equal(x, y)
        assert a["end"] == b["end"]
    rng = np.random.default_rng(123)
    obs = rng.standard_normal((90, 24)).astype("f")
    obs[:, 23] = 0
    obs[:, 17:19] = 1
    flip = obs.copy()
    flip[:, [1, 3, 9, 11, 12, 14, 16, 20, 22]] *= -1
    flip[:, [4, 5]] = obs[:, [5, 4]]
    policy = drive(side(extend(w), rng.normal(size=13)), rng.normal(size=13))
    if extra:
        for axis in range(2):
            policy = perturb(policy, rng.normal(size=13), axis)
    tray = Actor(True).export()
    a = native.replay(policy, tray, obs)
    b = native.replay(policy, tray, flip)
    for x, y in zip(a, b, strict=True):
        np.testing.assert_allclose(x[2], np.array(y[2]) * [1, -1], atol=2e-5)
    obs[:, 13:20] = 0
    c = native.replay(policy, tray, obs)
    for x, y in zip(a, c, strict=True):
        np.testing.assert_array_equal(x[2], y[2])
    obs[45, 23] = 1
    after = native.replay(policy, tray, obs)[45:]
    fresh = native.replay(policy, tray, obs[45:])
    for x, y in zip(after, fresh, strict=True):
        np.testing.assert_array_equal(x[2], y[2])
    print("zero, mirror, reset and isolation OK", len(v))


if __name__ == "__main__":
    check()
    check((expand, project))

    check((v76v.expand, v76v.project))
    check((v76w.expand, v76w.project))
