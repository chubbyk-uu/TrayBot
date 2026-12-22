"""V5 训练。Actor 只接收 48 维可见量，Critic 独立拟合两种时间尺度。"""

import numpy as np
import torch
from torch import nn
from v5_reward import SCALE


class Actor(nn.Module):
    def __init__(self):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(48, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, 3))
        nn.init.zeros_(self.net[-1].weight)
        nn.init.zeros_(self.net[-1].bias)
        perm = list(range(48))
        for j in (7, 26):
            perm[j], perm[j + 1] = j + 1, j
        sign = torch.ones(48)
        sign[[2, 4, 6, 10, 12, 14, 17, 20, 22, 29, 30, 32, 33, 35, 38, 40, 42, 46]] = -1
        self.register_buffer("perm", torch.tensor(perm))
        self.register_buffer("sign", sign)
        self.register_buffer("flip", torch.tensor([1.0, 1.0, -1.0]))

    def forward(self, x):
        return 0.5 * (self.net(x) + self.net(x.index_select(-1, self.perm) * self.sign) * self.flip)

    def flat(self):
        return nn.utils.parameters_to_vector(self.parameters()).detach().cpu().numpy()


def log_ratio(a, mu, sigma, rho):
    # Condition on the sampled block matrix. Its density cancels in the joint
    # ratio. Use the pre-tanh latent even when the physical gate is closed.
    y = a[..., 94:97] - a[..., 91:94]
    return ((y - a[..., 88:91]).square() - (y - mu).square()).sum(-1) / (2 * sigma**2 * (1 - rho**2))


class Critic(nn.Module):
    def __init__(self):
        super().__init__()
        self.register_buffer("scale", torch.tensor(SCALE))
        self.trunk = nn.Sequential(
            nn.Linear(89, 256),
            nn.LayerNorm(256),
            nn.SiLU(),
            nn.Linear(256, 256),
            nn.SiLU(),
            nn.Linear(256, 128),
            nn.SiLU(),
        )
        self.head = nn.Linear(128, 2)

    def forward(self, x):
        return self.head(self.trunk(x)) * self.scale

    def loss(self, x, y):
        return ((self(x) - y) / self.scale).square().mean(0)


def init(seed):
    torch.manual_seed(seed)
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    torch.set_float32_matmul_precision("high")
    return "cuda" if torch.cuda.is_available() else "cpu"


def tensor(x, device):
    return torch.as_tensor(np.ascontiguousarray(x), dtype=torch.float32, device=device)
