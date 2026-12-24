"""冻结输入和轨迹后，比较 1b 与 1c 的奖励方向、响应与部署隔离。"""

import sys
from pathlib import Path

import numpy as np
import torch
from e6 import write
from v761_eval import actor
from v761_train import D, M, S
from v761b_course import pool, road_score
from v761c import BASE, RecoveryPPO, recovery_course, recovery_score


def audit():
    for i in range(40):
        a = recovery_course(i)
        assert len(a) == 48 and sum("rotate" in s for s in a) == 12
        assert sum(s.get("active_deck", False) for s in a) == 9
        assert sum("push_x_Ns" in s.get("challenge", {}) for s in a) == 8
        assert sum(s.get("kind") == "uphill" for s in a) == 3
        assert sum(s.get("kind") == "route" for s in a) == 4
    w = np.load(BASE)
    b = pool(recovery_course(2, 920000000)).rollout(
        6500, w, np.zeros((48, 400, 2), "f")
    )
    assert np.isfinite(b).all()
    net = actor(w).float()
    q = torch.from_numpy(b[:, ::13, :S].copy())
    mu = net(q[..., :D])
    q[..., D:] = 1000
    torch.testing.assert_close(mu, net(q[..., :D]), rtol=0, atol=0)
    np.testing.assert_allclose(mu.detach(), b[:, ::13, 2 * S : 2 * S + 2], atol=2e-5)
    # The stored current latch controls the gradient, including during road resets.
    owner = type("Reference", (), {"reference": net})()
    x = q.reshape(-1, S).clone()
    y = net(x[:, :D]).detach() + 0.08
    x[:, 127] = 0
    assert RecoveryPPO.penalty(owner, x, y) == 0
    x[:, 127] = 1
    assert RecoveryPPO.penalty(owner, x, y) > 0
    # Dense scan checks that deliberate errors never earn back more in soft costs.
    z = np.zeros((1, 601, b.shape[2]), "f")
    z[..., M] = 0.02
    z[..., M + 11] = 4
    z[..., M + 2] = np.arange(601) / 100
    for hard in [0, 1]:
        z[..., M + 5] = 0.61 * hard
        z[..., M + 8 : M + 10] = hard
        assert np.all(np.diff(recovery_score(z)) < 0)
    rows = []

    def compare(label, p, r, mask):
        vals = []
        for fn in [road_score, recovery_score]:
            vals.append(float((fn(p) - fn(r))[mask].mean()))
        assert vals[-1] > 0, (label, vals)
        rows.append(
            {"probe": label, "n": int(mask.sum()), "gain_b": vals[0], "gain_c": vals[1]}
        )

    road = b[..., M + 11] == 4
    for name, lo, hi in [
        ("precision", 0.02, 0.05),
        ("recovery", 0.4, 0.8),
        ("large", 1.0, 1.5),
    ]:
        slow = b.copy()
        fast = b.copy()
        slow[..., M + 2] = hi
        fast[..., M + 2] = lo
        compare(name, fast, slow, road)
    assert all(r["gain_c"] > r["gain_b"] for r in rows)
    for label, idx in [("slew", 9), ("sat", 8), ("lean", 5), ("yaw", 3), ("path", 4)]:
        worse = b.copy()
        worse[..., M + idx] = abs(worse[..., M + idx]) + 0.2
        compare(label, b, worse, road)
    for label, idx, lo, hi in [("drift", 6, 0, 0.01), ("failure", 1, 1, 2)]:
        a = b.copy()
        a[..., M + 7] = 1
        c = a.copy()
        a[..., M + idx] = lo
        c[..., M + idx] = hi
        compare(label, a, c, road)
    # Matched speed magnitude and posture. Only reverse the velocity error.
    a = b.copy()
    a[..., S + D + 2] = 1
    a[..., S + 1] = 0
    a[..., S + 116] = 0
    a[..., M + 12] = a[..., M + 14] - 0.4
    c = a.copy()
    c[..., M + 12] = c[..., M + 14] + 0.4
    compare("overshoot", a, c, road)
    c = a.copy()
    c[..., S + 1] = 2
    compare("outward", a, c, road)
    assert recovery_score(b).max() <= 3.18001
    mask = (b[..., M + 11] == 4) & (b[..., M + 2] > 0.4)
    improved = b.copy()
    improved[..., M + 2] *= 0.5
    improved[..., M + 8] = 1
    improved[..., M + 9] = 0.4
    compare("halve_error_use_torque", improved, b, mask)
    return rows


if __name__ == "__main__":
    data = audit()
    if len(sys.argv) > 1:
        write(Path(sys.argv[1]), data)
    print(len(data), "fixed rollout reward checks passed")
