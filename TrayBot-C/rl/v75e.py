"""Parallel residual in normalized target coordinates. Base weights run only in C++."""

import numpy as np
import torch
from v7 import mlp
from v72 import Agent, D
from v73 import Actor
from v75d import BASE, EXTRA, MEMORY
from v75e_memory import CROSS

FEATURES = MEMORY | CROSS | 512
WIDTH = D + EXTRA
PARAMS = (WIDTH + 1) * 128 + 129 * 64 + 65 * 4


class Residual(Actor):
    def __init__(self):
        super().__init__()
        self.net = mlp([WIDTH, 128, 64, 4])
        torch.nn.init.zeros_(self.net[-1].weight)
        torch.nn.init.zeros_(self.net[-1].bias)
        self.perm = torch.cat([self.perm, torch.arange(D, WIDTH)])
        self.sign = torch.cat(
            [self.sign, torch.tensor([1.0, 1.0, -1.0, -1.0, 1.0, -1.0, -1.0, -1.0])]
        )
        self.base = np.load(BASE)

    def forward(self, x):
        # Exploration is added in this coordinate system after gating the mean.
        # Therefore the sampled Gaussian has full support even at rest.
        gate = 1.0 - torch.exp(-(x[:, 27] * 15).square() - (x[:, 28] * 5).square())
        return super().forward(x) * gate[:, None]

    def export(self):
        return np.concatenate([self.base, super().export()])


def model(device="cuda"):
    return Agent(device=device, actor_cls=Residual)
