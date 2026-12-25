"""纯 PPO 的单路更新检查。底盘和托盘各自检查，不重新生成前馈动作。"""

import math

import torch
from v7 import logprob
from v76pure_sample import exploration_std


class RejectedStep(Exception):
    """Finite KL stayed above the limit, with parameters and Adam restored."""


def policy_mean(actor, obs):
    """An FP64 observation opts the whole update into high precision, including KL."""
    if obs.dtype != torch.float64:
        return actor(obs)
    params = {name: p.double() for name, p in actor.named_parameters()}
    return torch.func.functional_call(actor, params, (obs,))


@torch.no_grad()
def guarded_step(actor, optimizer, obs, raw, mu, sigma, scale, groups, *, wheels,
                 park_floor=0.010, tray_park_floor=None, report=None):
    """Try one Adam step. Stop this head for the batch on any backtrack.

    mu and sigma are the stored behavior distribution, even on later epochs.
    Groups are overlapping masks of the same batch. Ignore empty groups.
    """
    limit = 0.005 if wheels else 0.01
    old = logprob(mu, raw, sigma)
    masks = torch.stack(tuple(groups)).reshape(len(groups), -1).to(obs.dtype)
    counts = masks.sum(1).clamp_min(1.0)

    def divergence():
        mean = policy_mean(actor, obs)
        std = exploration_std(actor, scale, wheels=wheels, park_floor=park_floor,
                              tray_park_floor=tray_park_floor)
        diff = logprob(mean, raw, std) - old
        sampled = diff.expm1() - diff
        # KL(old || new), including changes to the learned std across the floor.
        analytic = (
            (std / sigma).log() + (sigma.square() + (mu - mean).square()) / (2 * std.square()) - 0.5
        ).sum(-1)
        by_group = masks @ torch.stack((sampled, analytic), dim=-1)
        return (by_group / counts[:, None]).amax(1)

    params = list(actor.parameters())
    previous = [p.clone() for p in params]
    # A rejected trial must not advance Adam's bias correction or momentum.
    # Adam creates its per-parameter state lazily, including on the first batch.
    saved = {
        p: {k: v.clone() if torch.is_tensor(v) else v for k, v in optimizer.state[p].items()}
        for p in params if p in optimizer.state
    }
    optimizer.step()
    actor.log_std.clamp_(min=actor.floor, max=torch.zeros_like(actor.floor))
    proposed = current = divergence()
    initial = kl = proposed.max().item()
    if report is not None:
        report["proposed"] = proposed
    for halves in range(13):
        if math.isfinite(kl) and kl <= limit:
            if report is not None:
                report["accepted"] = current
            return initial, kl, halves
        if halves < 12 and math.isfinite(kl):
            # Equivalent to a smaller LR on this step. Preserve Adam moments.
            for p, old_p in zip(params, previous, strict=True):
                p.lerp_(old_p, 0.5)
        else:
            for p, old_p in zip(params, previous, strict=True):
                p.copy_(old_p)
                if p in saved:
                    optimizer.state[p] = saved[p]
                else:
                    optimizer.state.pop(p, None)
            if not math.isfinite(kl):
                raise FloatingPointError("nonfinite Actor KL")
            raise RejectedStep(f"finite KL {kl} after 12 halvings")
        current = divergence()
        kl = current.max().item()
