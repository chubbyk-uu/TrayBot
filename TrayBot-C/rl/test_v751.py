"""Check reward deltas and replay the expanded monitor against frozen V7.5."""

import numpy as np
from e6 import REF, read
from v74 import M, wide_reward
from v751 import monitor, reward


def check():
    x = np.zeros((1, 5, M + 28), dtype="f")
    m = x[..., M:]
    m[..., 0] = 0.02
    x[..., 152] = 1
    m[..., 2] = (np.array([0, 0.012, 0.035, 0.070, 0.11])) ** 2

    # At perfect tracking the speed and yaw bonuses are known constants.
    def delta():
        return reward(x) - wide_reward(x)

    expected = 0.05 * 5.35 + 0.15 * 0.53
    np.testing.assert_allclose(delta(), expected - 0.06 * np.exp(-m[..., 2] / 0.012**2), atol=4e-7)
    assert (np.diff(reward(x)) < 0).all()
    before = delta()
    m[..., 18] = 0.025
    np.testing.assert_array_equal(before, delta())
    x[..., 152] = 0
    np.testing.assert_allclose(delta(), expected - 0.025 * np.tanh(1.0), atol=4e-7)
    m[..., 5] = 1.0
    braking = delta()
    m[..., 18] = 0
    np.testing.assert_array_equal(braking, delta())
    m[..., 0] = 0.01
    np.testing.assert_allclose(delta(), braking / 2, atol=4e-7)
    m[..., 0] = 0.02
    m[..., 5] = 0
    x[..., 153] = 0.6
    m[..., 6] = np.arange(5) * 0.05
    assert (np.diff(reward(x)) < 0).all()
    m[..., 6] = 0
    m[..., 5] = np.arange(5) * 0.05
    assert (np.diff(reward(x)) < 0).all()
    frozen = REF / "rl-v75/stage2"
    scores = {r["id"]: r for r in read(frozen / "scores.tsv") if r["half"] == "False"}
    manual = {r["case"]: r for r in read(frozen / "manual.tsv") if r["half"] == "False"}
    rows = monitor(np.load(frozen / "actor.npy"), 4883)
    assert len({r["case"] for r in rows}) == 12
    for row in rows:
        key = row["case"]
        ref = scores[key] if key in scores else manual[key]
        assert (str(row["passed"]), row["end"]) == (ref["passed"], ref["end"])
        for k in ("speed", "yaw", "peak", "rms"):
            assert row[k] == float(ref["ball" if k == "rms" and key in manual else k])
    print("reward, 10 fast M3 cases and two long replays OK")


if __name__ == "__main__":
    check()
