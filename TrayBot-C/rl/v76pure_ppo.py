"""纯 PPO 的单路更新检查。底盘和托盘各自检查，不重新生成前馈动作。"""

import math

import torch
from v7 import logprob
from v76pure_sample import exploration_std


@torch.no_grad()
def guarded_step(actor, optimizer, obs, raw, mu, sigma, scale, groups, *, wheels, park_floor=0.010):
    """Try one Adam step. Stop this head for the batch on any backtrack.

    mu and sigma are the stored behavior distribution, even on later epochs.
    Groups are overlapping masks of the same batch. Ignore empty groups.
    """
    limit = 0.005 if wheels else 0.01
    old = logprob(mu, raw, sigma)
    masks = torch.stack(groups).reshape(len(groups), -1).float()
    counts = masks.sum(1).clamp_min(1.0)

    def divergence():
        mean = actor(obs)
        std = exploration_std(actor, scale, wheels=wheels, park_floor=park_floor)
        diff = logprob(mean, raw, std) - old
        sampled = diff.expm1() - diff
        # KL(old || new), including changes to the learned std across the floor.
        analytic = (
            (std / sigma).log() + (sigma.square() + (mu - mean).square()) / (2 * std.square()) - 0.5
        ).sum(-1)
        by_group = masks @ torch.stack((sampled, analytic), dim=-1)
        return (by_group / counts[:, None]).max().item()

    params = list(actor.parameters())
    previous = [p.clone() for p in params]
    optimizer.step()
    initial = kl = divergence()
    for halves in range(13):
        if math.isfinite(kl) and kl <= limit:
            return initial, kl, halves
        if halves < 12 and math.isfinite(kl):
            # Equivalent to a smaller LR on this step. Preserve Adam moments.
            for p, old_p in zip(params, previous, strict=True):
                p.lerp_(old_p, 0.5)
        else:
            for p, old_p in zip(params, previous, strict=True):
                p.copy_(old_p)
            raise FloatingPointError("Actor KL invalid or still over limit, abort batch")
        kl = divergence()
