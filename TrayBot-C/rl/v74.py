"""V7.4. Fixed reference timing and relative observations for an incremental servo."""

import numpy as np
import torch
from v72 import Agent as PPO
from v72 import D, M
from v73 import Actor as Base
from v73 import evaluate as frozen
from v73 import lanes, pool
from v73 import reward as base_reward

RELATIVE, LATERAL, INTEGRAL, EXTENDED, FORCE = 1, 2, 4, 8, 16
WORLD = 32 | RELATIVE | LATERAL


def expand(w):
    head = w[: 256 * D].reshape(256, D)
    return np.r_[np.pad(head, ((0, 0), (0, 2))).ravel(), w[256 * D :]]


def wide_reward(b):
    # Leave the inner 35 mm untouched. Smooth, bounded loss at larger radii.
    m = b[..., M:]
    d = np.maximum(0.0, np.sqrt(m[..., 2]) - 0.035) / 0.060
    return base_reward(b) - 0.14 * (d * d / (1 + d * d)) * (m[..., 0] / 0.02)


class Actor(Base):
    def __init__(self, features):
        super().__init__()
        self.relative = features & RELATIVE
        if features & EXTENDED:
            layer = self.net[0]
            layer.weight = torch.nn.Parameter(torch.nn.functional.pad(layer.weight, (0, 2)))
            layer.in_features += 2
            self.perm = torch.cat((self.perm, torch.tensor([D, D + 1])))
            self.sign = torch.cat((self.sign, torch.tensor([1.0, -1.0])))

    def forward(self, x):
        if self.relative:
            x = x.clone()
            x[:, 152] = x[:, 152] - x[:, 27]
            x[:, 27] = 0
        return super().forward(x)


def reward(b):
    m = b[..., M:]
    # Additional positive shaping, using relative ball velocity in plate axes.
    # Terminal cost, raw command, physical actuator and official score are unchanged.
    future = 0.24 / (1 + (m[..., 25] / 0.055) ** 2)
    margin = 0.16 / (1 + (m[..., 3] / 0.080) ** 4)
    return base_reward(b) + (future + margin) * (m[..., 10] == 0) * m[..., 0] / 0.02


def agent(flags, w=None, shaping=False, device="cuda", wide=False):
    if shaping and wide:
        raise ValueError("choose one reward")
    return PPO(
        w,
        device,
        actor_cls=lambda: Actor(flags),
        reward_fn=wide_reward if wide else reward if shaping else base_reward,
    )


def engine(flags):
    def evaluate(specs, w):
        return frozen([dict(s, features=flags) for s in specs], w)

    return evaluate


class Grid:
    """Increase sampling of difficult bins and neighbors of mastered cells."""

    def __init__(self):
        self.mastery = np.zeros((5, 4))
        self.count = np.zeros(20, dtype=int)

    def cdf(self):
        hit = self.mastery > 0.6
        neighbor = np.pad(hit, 1)
        edge = neighbor[2:, 1:-1] | neighbor[:-2, 1:-1] | neighbor[1:-1, 2:] | neighbor[1:-1, :-2]
        weights = (0.30 + edge + 0.8 * (1 - self.mastery)) * np.array([1, 1, 1.2, 1.6, 2.6])[
            :, None
        ]
        weights[:, 3] *= 1.6
        c = np.cumsum(weights)
        return c / c[-1]

    def update(self, b):
        m = b[..., -28:]
        use = (m[..., 24] >= 0) & (((m[..., 26] >= 225) & (m[..., 26] < 550)) | (m[..., 1] > 1))
        good = (m[..., 5] < 0.1) & (m[..., 6] < 0.1) & (m[..., 3] < 0.03) & (m[..., 1] <= 1)
        k = m[..., 24][use].astype(int)
        n = np.bincount(k, minlength=20)
        self.count += n
        score = np.bincount(k, good[use].astype(float), minlength=20) / np.maximum(1, n)
        self.mastery.flat[:] += (1 - np.exp(-n / 1500)) * (score - self.mastery.ravel())


class Sampler:
    """Each 24-lane bank owns separate physical state across PPO batches."""

    def __init__(self, stage, seed, flags, banks):
        self.groups = []
        for j in range(banks):
            specs = [
                dict(c, features=flags, seed_stride=banks * 24) for c in lanes(stage, seed + 24 * j)
            ]
            self.groups.append(pool(specs))
        self.stage = stage

    def sample(self, w, noise, level, soft, grid=None):
        cdf = grid.cdf() if grid else None
        result = []
        for group, z in zip(self.groups, np.split(noise, len(self.groups)), strict=True):
            if grid:
                group.curriculum(cdf)
            result.append(group.rollout(w, z, self.stage, level, 800, soft))
        return np.concatenate(result) if len(result) > 1 else result[0]
