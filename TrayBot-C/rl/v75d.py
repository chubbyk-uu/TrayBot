"""保留已验证的世界系策略，PPO 只训练首层新增观测的 2,048 个系数和探索尺度。"""

import numpy as np
import torch
from e6 import REF
from v72 import Agent, D
from v74 import WORLD, Actor
from v751 import reward

MEMORY = WORLD | 64
BASE = REF / "rl-v753/actor.npy"
EXTRA = 8


class MemoryActor(Actor):
    def __init__(self):
        super().__init__(WORLD)
        self.net.requires_grad_(False)
        self.projection = torch.nn.Parameter(torch.zeros(256, EXTRA))
        self.register_buffer(
            "parity", torch.tensor([1.0, 1.0, -1.0, -1.0, 1.0, -1.0, -1.0, -1.0])
        )

    def forward(self, x):
        head, z = x.split([D, EXTRA], -1)
        y = head.clone()
        y[:, 152] -= y[:, 27]
        y[:, 27] = 0

        def branch(a, b):
            h = self.net[0](a) + torch.nn.functional.linear(b, self.projection)
            return self.net[4](self.net[3](self.net[2](self.net[1](h))))

        return 0.5 * (
            branch(y, z)
            + branch(y[:, self.perm] * self.sign, z * self.parity) * self.flip
        )

    def export(self):
        return np.concatenate(
            [super().export(), self.projection.detach().cpu().numpy().ravel()]
        )


def model(device="cuda"):
    m = Agent(np.load(BASE), device=device, actor_cls=MemoryActor, reward_fn=reward)
    m.actor_dim = D + EXTRA
    return m
