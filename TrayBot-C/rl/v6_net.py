"""四维修正均值，左右镜像与原生推理一致。"""

import torch
from torch import nn
from v5_net import Actor as BaseActor


class Actor(BaseActor):
    def __init__(self):
        super().__init__()
        self.net[-1] = nn.Linear(64, 4)
        self.flip = torch.tensor([1.0, -1.0, 1.0, -1.0])
        self.skip = nn.Linear(2, 1, bias=False)
        for layer in (self.net[-1], self.skip):
            for p in layer.parameters():
                nn.init.zeros_(p)

    def forward(self, x):
        u = super().forward(x)
        tray = self.skip(torch.stack([x[..., 19:21], x[..., 21:23]], -1)).squeeze(-1)
        return torch.cat([u[..., :2], u[..., 2:] + tray], -1)


def log_ratio(z, mean, sigma):
    y = z[..., 92:96]
    return 0.5 * (((y - z[..., 88:92]) / sigma).square() - ((y - mean) / sigma).square()).sum(-1)
