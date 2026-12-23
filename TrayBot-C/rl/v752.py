"""V7.5.2 只影响训练尾段和参数导出，采样始终使用当前 Actor。"""

import numpy as np
import torch
from v72_train import BUDGET

START = 3500
TOTAL = BUDGET[2]
ALPHA = 1 / 64


def schedule(i):
    if i <= START:
        return {}
    start_lr = 0.00008 + 0.00022 * (1 - START / TOTAL)
    lr = 0.000025 + (start_lr - 0.000025) * (TOTAL - i) / (TOTAL - START)
    return {"actor_lr": lr, "kl_stop": 0.015}


class Average:
    def __init__(self, initial):
        self.weights = initial.copy()

    def update(self, raw):
        self.weights += ALPHA * (raw - self.weights)


@torch.no_grad()
def shorten(params, previous, divergence, kl):
    """Change only the effective Actor step. Keep Adam moments and CUDA buffer addresses."""
    halves = 0
    while kl > 0.025 and halves < 12:
        for p, old in zip(params, previous, strict=True):
            p.lerp_(old, 0.5)
        kl = divergence()
        halves += 1
    if not np.isfinite(kl) or kl > 0.025:
        raise FloatingPointError("invalid KL after Actor step")
    return kl, halves
