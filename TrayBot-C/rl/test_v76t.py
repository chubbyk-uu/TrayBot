import numpy as np
import v76_native as native
from v76 import Actor
from v76t import BASE, drive, extend, side
from v76u import expand, project
from v761_eval import simulate
from v761b_eval import roads


def check(extra=False):
    w = np.load(BASE.parent / "actor.npy")
    v = extend(w)
    if extra:
        v = expand(v)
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
            policy = project(policy, rng.normal(size=13), axis)
    tray = Actor(True).export()
    a = native.replay(policy, tray, obs)
    b = native.replay(policy, tray, flip)
    for x, y in zip(a, b, strict=True):
        np.testing.assert_allclose(x[2], np.array(y[2]) * [1, -1], atol=2e-5)
    obs[:, 13:20] = 0
    c = native.replay(policy, tray, obs)
    for x, y in zip(a, c, strict=True):
        np.testing.assert_array_equal(x[2], y[2])
    print("T zero, mirror and isolation OK")


if __name__ == "__main__":
    check()
    check(True)
