"""Ideal straight, level cruise. No trim data is used for training."""

import sys
from pathlib import Path

import numpy as np
import torch
from e6 import write
from v72 import MODE, D
from v72 import Actor as Legacy
from v73 import Actor

COMMANDS = (-3.0, -2.2, -1.2, -0.3, 0.0, 0.3, 0.6, 1.2, 1.6, 1.8, 2.0, 2.2, 2.5, 3.0, 3.3)


def cruise(v, command, height, mode, legacy):
    # Six identical frames, fresh estimates, centered ball, valid beams of age 5 ms.
    # Previous setpoint equals encoder speed; that is zero increment for V7.3.
    x = np.zeros((len(v), D), "f")
    for k in range(0, 150, 25):
        x[:, k + 2] = v
        x[:, k + 4 : k + 6] = v[:, None] * 8 / (8 if legacy else 10)
        if legacy:
            x[:, k + 18 : k + 20] = v[:, None] * 8 / 36
    x[:, 152] = command / 3
    x[:, 157] = (height - 830) / 200
    x[:, 158] = 0.25 * (mode == "linear_density")
    x[:, 160] = np.clip((command - v) / 0.4, -5, 5)
    return x


@torch.no_grad()
def scan(w, legacy=False, full=True):
    with torch.random.fork_rng(devices=[]):
        actor = Legacy() if legacy else Actor()
    torch.nn.utils.vector_to_parameters(torch.from_numpy(w), actor.net.parameters())
    rows = []
    v = np.arange(-370, 371) / 100
    shapes = [(h, m) for h in (630, 730, 830, 930, 1030) for m in MODE] if full else [(830, MODE[0])]
    for h, mode in shapes:
        for c in COMMANDS:
            x = torch.from_numpy(cruise(v, c, h, mode, legacy))
            mu = (0.5 * actor(x)).tanh().numpy()
            goal = mu[:, 0] * 36 if legacy else np.clip(v * 8 + 12 * mu[:, 0], -42, 42)
            tau = goal - v * 8
            zero = np.flatnonzero(tau == 0)
            ids = np.flatnonzero(tau[:-1] * tau[1:] < 0)
            roots = np.sort(np.r_[v[zero], v[ids] - tau[ids] * 0.01 / (tau[ids + 1] - tau[ids])])
            nearest = roots[np.argmin(abs(roots - c))] if len(roots) else None
            idx = round(c * 100) + 370
            rows.append(
                {
                    "height": h,
                    "mode": mode,
                    "ref": c,
                    "torque": tau[idx],
                    "pitch_deg": np.rad2deg(0.48 * mu[idx, 2]),
                    "count": len(roots),
                    "nearest": nearest,
                    "roots": ",".join(f"{r:.6f}" for r in roots) or "none",
                }
            )
    return rows


if __name__ == "__main__":
    torch.set_num_threads(1)
    write(Path(sys.argv[2]), scan(np.load(sys.argv[1]), legacy="--legacy" in sys.argv[3:]))
