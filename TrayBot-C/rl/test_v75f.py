"""Endpoint identity, decision clock, retrigger, reset and mirror checks."""

import numpy as np
import v71_native as native
from test_v75e import cases
from v74 import engine
from v75f import FUSION, RAPID, SCALE, TURN, D, E, frozen, pack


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
    # A slow turn on uneven pavement should not trigger a vertical bounce.
    frames.fill(0)
    frames[:, 27] = 0.4
    frames[0, 23:25] = [0.65, 1.0]
    frames[2, 24] = -0.98
    frames[40, 27] = 1.0
    frames[40, 23] = -0.8
    frames[42, 161] = 3.5
    frames[42, 2] = 2.0
    refined = np.array(native.gate75f(frames, SCALE))
    assert (refined[:2] == 0).all() and (refined[2:22] == SCALE).all()
    assert 0 < refined[22] < SCALE and refined[33] == 0
    assert (refined[40:62] == SCALE).all() and refined[82] == 0
    frames[:, [22, 23, 161]] *= -1
    np.testing.assert_array_equal(refined, native.gate75f(frames, SCALE))
    frames.fill(0)
    frames[1, 28] = 0.6
    frames[1, 53] = 1.0
    frames[2, 28] = 1.0
    frames[8, 53] = -2.0
    anticipatory = native.gate75f(frames, SCALE, True)
    assert anticipatory[:3] == [0.0, 0.0, 1.0]
    assert 0 < anticipatory[7] < 1 and anticipatory[8] == 1 and anticipatory[49] == 0
    frames *= -1
    np.testing.assert_array_equal(anticipatory, native.gate75f(frames, SCALE, True))
    assert not any(native.gate75f(frames, SCALE))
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
        reports, refined = engine(RAPID)(
            [dict(s, fusion_trace=True) for s in plan], pack(scale=SCALE)
        )
        assert refined[:, :, -1].max() == SCALE
        for m, a in zip(reports, refined, strict=True):
            t = a[: m["counts"]["physics"]]
            assert np.isfinite(t).all()
            assert np.abs(t[:, 18:20]).max() <= 42
            assert np.abs(t[:, 32:34]).max() <= np.float32(0.48)
            assert np.abs(t[:, 22:24]).max() <= 8
            assert np.abs(t[:, 42:44]).max() <= 4
            np.testing.assert_array_equal(
                t[:, -1], np.repeat(t[::step, -1], step)[: len(t)]
            )
        _, repeat = sim([plan[-1]], pack())
        np.testing.assert_array_equal(repeat[0], x[-1, :, :-1])
    print("V7.5-F gate and dual-clock endpoints passed")


if __name__ == "__main__":
    check()
