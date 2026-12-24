"""Endpoint identity, decision clock, retrigger, reset and mirror checks."""

import numpy as np
import v71_native as native
from test_v75e import cases
from v74 import engine
from v75f import D, E, FUSION, TURN, frozen, pack


def check():
    frames = np.zeros((120, native.dim72), dtype="f")
    frames[3, 23] = 1
    frames[32, 24] = -0.97
    gain = np.asarray(native.gate75f(frames))
    assert (gain[:3] == 0).all() and (gain[3:23] == 1).all()
    assert 0 < gain[31] < 1 and gain[32] == 1 and (gain[72:] == 0).all()
    frames[:, 23] *= -1
    np.testing.assert_array_equal(native.gate75f(frames), gain)
    assert native.gate75f(frames[:3]) == [0] * 3
    sim = engine(FUSION)
    for half in (False, True):
        plan = [
            dict(cases()[i], half=half, servo_trace=True) for i in (0, 2, 15, 17, 35)
        ]
        for endpoint, src in enumerate([D, E]):
            flags, w = frozen(src)
            _, expected = engine(flags if endpoint else TURN)(plan, w)
            _, actual = sim(plan, pack(endpoint, endpoint))
            np.testing.assert_array_equal(actual, expected)
        reports, x = sim([dict(s, fusion_trace=True) for s in plan], pack())
        triggered = False
        for m, a in zip(reports, x, strict=True):
            n = m["counts"]["physics"]
            f = a[:n, -1]
            step = 20 * (1 + half)
            np.testing.assert_array_equal(f, np.repeat(f[::step], step)[:n])
            assert f[0] == 0 and 0 <= f.min() <= f.max() <= 1
            triggered |= np.any((f > 0) & (f < 1))
        assert triggered
        # Same cold start even after other trajectories have exercised the gate.
        _, repeat = sim([plan[-1]], pack())
        np.testing.assert_array_equal(repeat[0], x[-1, :, :-1])
    print("V7.5-F gate and dual-clock endpoints passed")


if __name__ == "__main__":
    check()
