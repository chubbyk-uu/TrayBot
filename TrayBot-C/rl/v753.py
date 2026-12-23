"""V7.5.3 驻车标定。只允许改变第一层的 parked 列。"""

import json
import sys
from pathlib import Path

import numpy as np
import torch
from e6 import REF, check, digest, write
from v72 import D
from v74 import WORLD, Actor
from v752_eval import FAST

BASE = REF / "rl-v752/stage2"
PARK = 159
RETENTION = 0.5


def rest():
    # Six identical frames, zero velocity and angles, centered ball, valid beams of age 5 ms.
    x = torch.zeros(len(FAST), D, dtype=torch.double)
    for j, s in enumerate(FAST):
        x[j, 157] = (s["height"] - 830) / 200
        x[j, 158] = 0.25 * (s["mode"] == "linear_density")
    x[:, PARK] = 0.25
    return x


def actor(w):
    net = Actor(WORLD)
    torch.nn.utils.vector_to_parameters(
        torch.from_numpy(w.copy()), net.net.parameters()
    )
    return net.double()


def jacobian(y, p):
    return torch.stack(
        [torch.autograd.grad(t, p, retain_graph=True)[0][:, PARK] for t in y]
    )


def response(net):
    x = rest().requires_grad_()
    y = net(x)
    slopes = []
    for k in [2, 3]:
        g = torch.autograd.grad(y[:, k].sum(), x, create_graph=True)[0]
        # Change the same physical variable in every history frame.
        for j in (k + 8, k + 10):
            slopes.append(g[:, j:150:25].sum(1))
    return y[:, [0, 2]], torch.stack(slopes, 1)


def solve(net, error, rcond):
    p = net.net[0].weight
    j = jacobian(error, p)
    step = torch.linalg.lstsq(j, -error.detach(), rcond=rcond, driver="gelsd").solution
    with torch.no_grad():
        p[:, PARK].add_(step)


def calibrate(w, scale):
    net = actor(w)
    y, g = response(net)
    target = g.detach().mean(0)
    err = (g.mean(0) - target * g.new_tensor(scale)) / target.abs()
    solve(net, torch.cat([100 * y.mean(0), err]), 1.0e-6)
    # Correct the nonlinear remainder in the mean equilibrium command.
    for _ in range(2):
        solve(net, net(rest())[:, [0, 2]].mean(0), 1.0e-6)
    return net.export().astype("f")


def compare(w, v):
    ids = np.flatnonzero(w != v)
    check(
        len(ids) > 0 and (ids < 256 * D).all() and (ids % D == PARK).all(),
        "non-parking weight changed",
    )
    a, b = actor(w), actor(v)
    x = torch.randn(
        512, D, dtype=torch.double, generator=torch.Generator().manual_seed(753)
    )
    x[:, PARK] = 0
    torch.testing.assert_close(a(x), b(x), rtol=0, atol=0)
    x[:, PARK] = 0.25
    torch.testing.assert_close(b(x[:, b.perm] * b.sign), b(x) * b.flip, rtol=0, atol=0)
    rows = []
    for arm, model in [("ema", a), ("park", b)]:
        y, g = response(model)
        x = rest().requires_grad_()
        torque = 12 * (model(x)[:, 0] / 2).tanh()
        dx = torch.autograd.grad(torque.sum(), x)[0][:, 150] / 150
        for s, t, r, d in zip(
            FAST, y.detach().numpy(), g.detach().numpy(), dx.tolist(), strict=True
        ):
            rows.append(
                {
                    "arm": arm,
                    "height": s["height"],
                    "mode": s["mode"],
                    "increment_per_mm": d,
                    "wheel_increment": 12 * np.tanh(t[0] / 2),
                    "world_pitch_deg": np.degrees(0.48 * np.tanh(t[1] / 2)),
                    **dict(zip(["x", "vx", "y", "vy"], r)),
                }
            )
    return rows


def save(out):
    torch.set_num_threads(1)
    out.mkdir()
    base = np.load(BASE / "actor.npy")
    w = calibrate(base, [RETENTION] * 4)
    write(out / "static.tsv", compare(base, w))
    np.save(out / "actor.npy", w)
    cfg = json.loads((BASE / "config.json").read_text())
    cfg.update(
        version="7.5.3",
        final_actor="park",
        parent_ema=digest(BASE / "actor.npy"),
        retention=RETENTION,
        out=str(out),
        actor_sha256=digest(out / "actor.npy"),
    )
    (out / "config.json").write_text(json.dumps(cfg, indent=2) + "\n")


if __name__ == "__main__":
    save(Path(sys.argv[1]))
