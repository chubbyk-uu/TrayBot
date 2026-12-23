"""V7.3 uses incremental wheel targets throughout collection, scoring and inference."""

import json

import numpy as np
import torch
import v71_native as native
from v7 import ROOT
from v71 import tracking
from v72 import Actor as BaseActor
from v72 import Agent as BaseAgent
from v72 import M
from v72 import lanes as designs
from v72 import reward as base_reward

START = (0.19, 0.28, 0.04, 0.04)
FLOOR = (0.012, 0.03, 0.002, 0.002)


def lanes(stage, seed):
    return [dict(c, task=0, sport=False, rotate=True) for c in designs(stage, seed)]


def pool(specs, reuse=True):
    return native.Pool(str(ROOT), json.dumps(specs), reuse, True, True)


def evaluate(specs, w, probe=False):
    rows, x = native.evaluate73(str(ROOT), json.dumps(specs), w, probe)
    rows = json.loads(rows)
    for r in rows:
        if not r["valid"] or r["end"] == "numeric":
            raise RuntimeError(r)
    return rows, x


class Actor(BaseActor):
    def __init__(self):
        super().__init__(initial=START)
        self.floor.copy_(torch.tensor(FLOOR).log())
        for k in range(0, 150, 25):
            self.perm[k + 18 : k + 20] = torch.tensor([k + 18, k + 19])
            self.sign[k + 19] = -1


def reward(b):
    m = b[..., M:]
    dt, end, v, yaw = m[..., 0], m[..., 1], m[..., 5], m[..., 6]
    # A zero stick alone can also mean braking. Fade in only at low actual speeds.
    still = (b[..., 152] == 0) & (b[..., 153] == 0)
    settled = still * np.exp(-((v / 0.055) ** 2) - (yaw / 0.10) ** 2)
    rest = settled * (0.10 * np.exp(-m[..., 13] / 0.010**2) - 0.035 * np.tanh(m[..., 18] / 0.025))
    extra = 0.03 * tracking(v) + rest - m[..., 20]
    return (
        base_reward(b) + extra * dt / 0.02 * np.where(m[..., 10] > 0, 0.05, 1.0) - 5 * (end > 1)
    ).astype("f")


class Agent(BaseAgent):
    def __init__(self, w=None, device="cuda"):
        super().__init__(w, device, actor_cls=Actor, reward_fn=reward)
