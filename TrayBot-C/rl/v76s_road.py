"""道路 PPO 只调整底盘的扰动观测通道。平地策略保持独立存档。"""

import argparse
from pathlib import Path

import numpy as np
import torch
from e6 import REF
from v76r import score
from v761_train import D, S
from v761b_train import run
from v761c import RecoveryPPO

SEED = 960000000
BASE = REF / "rl-v76/s-flat/ema.npy"


def action(model, x):
    obs = x[:, :D]
    rest = torch.zeros_like(obs)
    rest[:, 125:128] = obs[:, 125:128]
    zero = model(rest)[:, 0] * obs[:, 127]
    return model(obs) - torch.stack((zero, torch.zeros_like(zero)), dim=-1)


def columns():
    # Specific forces, bank, roll rate, tray roll rate,
    # and short/long error memory. No parking column.
    mask = torch.zeros(D)
    for f in (10, 11, 12, 13, 14, 16):
        mask[f:114:19] = 1
    mask[128:134] = 1
    return mask


class Road(RecoveryPPO):
    base = BASE
    seed = SEED
    warm_seed = 980000000
    probe_seed = 1000000000
    score = staticmethod(score)
    rates = (0.0001, 0.00007, 0.000025)
    std = (0.055, 0.075)

    def __init__(self):
        super().__init__()
        mask = columns().cuda()
        self.actor.net[0].weight.register_hook(lambda g: g * mask)
        for p in list(self.actor.net.parameters())[1:]:
            p.register_hook(torch.zeros_like)

    def sampler_weights(self):
        return np.append(self.actor.export(), np.float32(1))

    def action(self, x):
        return action(self.actor, x)

    def penalty(self, x, mu):
        # Protect familiar driving states without penalizing recoveries
        # just because they require a large torque.
        ref = action(self.reference, x)
        weight = torch.where(x[:, S - 1] < 3.5, 0.8, 0.015)
        change = 12 * (torch.tanh(0.5 * mu) - torch.tanh(0.5 * ref))
        return (weight * change.square().sum(-1)).mean()


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--steps", type=int, default=2000)
    cli.add_argument("--pause", action="store_true")
    a = cli.parse_args()
    if not 50 <= a.steps <= 2000:
        cli.error("50..2000 batches")
    run(a.out, a.steps, a.pause, Road)
