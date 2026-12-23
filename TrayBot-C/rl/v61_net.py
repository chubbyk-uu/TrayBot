"""原生策略的训练副本。只给 Critic 追加特权特征。"""

import numpy as np
import torch
from torch import nn
from v5_net import Actor as Mirror, Critic
from v61 import pd, visible


class Actor(Mirror):
    def __init__(self, hz):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(104, 128), nn.Tanh(), nn.Linear(128, 128), nn.Tanh(), nn.Linear(128, 4)
        )
        nn.init.zeros_(self.net[-1].weight)
        nn.init.zeros_(self.net[-1].bias)
        self.perm = torch.cat([self.perm, torch.arange(48, 104)])
        self.sign = torch.cat([self.sign, torch.ones(56)])
        self.sign[[48, 51, 53, 55, 57, 59, 61, 63, 68, 70]] = -1
        for k in range(72, 104, 8):
            self.sign[[k + 1, k + 3, k + 6, k + 7]] = -1
        self.flip = torch.tensor([1.0, -1.0, 1.0, -1.0])
        self.register_buffer("base", torch.from_numpy(pd(hz)[-2:]))

    def flat(self):
        return np.r_[super().flat(), self.base.detach().cpu().numpy()]

    def action(self, x, latent):
        y = latent * x[..., 71:72]
        tilt = x[..., 19:21] * self.base[0] + x[..., 21:23] * self.base[1]
        return torch.cat([y[..., :2], y[..., 2:] + tilt], -1).tanh()


class Value(Critic):
    def __init__(self):
        super().__init__()
        self.trunk[0] = nn.Linear(146, 256)


def value_input(z):
    return np.concatenate([visible(z), z[..., 48:88], z[..., 113:115]], -1).clip(-5, 5)


SIGMA = np.array([0.055, 0.04, 0.027, 0.027], "f")


def explore(n, hz, seed, rho=0.80):
    # The frozen block shift is exogenous. Condition the ratio on the draw,
    # including the independent innovation at every decision.
    rng = np.random.default_rng(seed)
    shift = rng.standard_normal((n, 160, 4), dtype="f").repeat(hz // 10, 1) * SIGMA * rho
    std = SIGMA * np.float32(np.sqrt(1 - rho * rho))
    noise = shift + std * rng.standard_normal(shift.shape, dtype="f")
    return noise, shift, std


def ratio_log(new, old, raw, shift, std):
    y = raw - shift
    return 0.5 * (((y - old) / std).square() - ((y - new) / std).square()).sum(-1)
