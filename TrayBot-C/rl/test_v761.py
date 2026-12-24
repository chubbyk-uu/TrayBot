import json

import numpy as np
import torch
import v76_native as native
from v7 import ROOT, gae, init
from v76 import Actor
from v761_train import SEED, D, M, S, score


def check():
    init(SEED)
    a = Actor()
    w = a.export()
    z = np.random.default_rng(SEED).normal(0, 0.2, (48, 400, 2)).astype("f")
    pool = native.ChassisPool(str(ROOT), SEED)
    b = pool.rollout(1, w, z)
    again = native.ChassisPool(str(ROOT), SEED)
    np.testing.assert_array_equal(
        b,
        np.concatenate(
            [again.rollout(1, w, z[:, :128]), again.rollout(1, w, z[:, 128:])], 1
        ),
    )
    end = b[..., M + 1]
    active = end[:, :-1] == 0
    np.testing.assert_array_equal(b[:, :-1, S : 2 * S][active], b[:, 1:, :S][active])
    assert (end > 1).any()
    x = torch.from_numpy(b[..., :D].reshape(-1, D))
    mu = a(x).detach().numpy().reshape(48, -1, 2)
    np.testing.assert_allclose(mu, b[..., 2 * S : 2 * S + 2], atol=2e-5)
    np.testing.assert_allclose(mu + z, b[..., 2 * S + 2 : M], atol=2e-5)
    assert (score(b)[end > 1] < 0).all()
    # Standing lanes time out, with the final pre-reset state still intact.
    c = native.ChassisPool(str(ROOT), SEED).rollout(1, w * 0, z * 0)
    assert (c[..., M + 1] == 1).any()
    assert np.all(np.linalg.norm(c[..., S : 2 * S][c[..., M + 1] == 1], axis=-1) > 0)
    adv, _ = gae(
        np.ones((1, 3)), np.array([[1, 2, 0]]), np.zeros((1, 3)), np.ones((1, 3))
    )
    np.testing.assert_allclose(adv, [[1.99, 1.0, 1.99]])
    from v761_eval import calibrate, simulate

    frozen = np.load(ROOT / "reference/rl-v76/1a/actor-200.npy")
    calibrated, rows = calibrate(frozen)
    assert len(rows) == 20 and np.isfinite(calibrated).all()
    for half in (False, True):
        spec = {
            "kind": "flat",
            "speed": 0.3,
            "yaw": 0.3,
            "seed": 760000100,
            "half": half,
            "plane": True,
            "test": "M3",
            "ms": 10000,
        }
        m, trace = simulate(frozen, spec)
        y, reason = native.probe(
            str(ROOT),
            json.dumps(spec),
            frozen,
            np.zeros(0, "f"),
            np.zeros((500, 6), "f"),
            True,
            True,
        )
        assert m["end"] == reason == "time" and m["counts"]["physics"] == 10000 * (
            1 + half
        )
        np.testing.assert_array_equal(trace[:, 14:18], y[int(half) :: 1 + half, 9:13])
        for j, lo, hi, ref, name in [
            (21, 4500, 5800, 0.3, "speed_mae"),
            (22, 7000, 8500, 0.3, "yaw_mae"),
            (21, 9000, 10000, 0.0, "stop_mae"),
        ]:
            actual = abs(y[lo * (1 + half) - 1 : hi * (1 + half) - 1, j] - ref).mean()
            assert abs(m[name] - actual) < 1e-9
    print("V7.6-1a: 48 lanes, reset, chunk boundary, pre-tanh and bootstrap OK")


if __name__ == "__main__":
    check()
