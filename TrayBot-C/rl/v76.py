"""V7.6 两路策略、转入道路时的更新限制和训练奖励。"""

from dataclasses import dataclass

import torch
import v76_native as native
from torch import nn


class Actor(nn.Module):
    def __init__(self, tray=False):
        super().__init__()
        mirror = torch.tensor(native.tray_mirror if tray else native.chassis_mirror)
        self.register_buffer("perm", mirror.abs().long() - 1)
        self.register_buffer("sign", mirror.sign())
        self.register_buffer("parity", torch.tensor([1.0, -1.0]))
        self.net = nn.Sequential(
            nn.Linear(len(mirror), 256),
            nn.ELU(),
            nn.Linear(256, 128),
            nn.ELU(),
            nn.Linear(128, 2),
        )
        self.log_std = nn.Parameter(
            torch.tensor([0.04, 0.04] if tray else [0.19, 0.28]).log()
        )
        self.register_buffer(
            "floor", torch.tensor([0.002, 0.002] if tray else [0.012, 0.03]).log()
        )

    def forward(self, x):
        # PPO always conditions on stored observations, including the sampled wheel action.
        x = x.detach()
        return 0.5 * (
            self.net(x) + self.net(x[..., self.perm] * self.sign) * self.parity
        )

    def distribution(self, x):
        sigma = self.log_std.clamp(max=0).maximum(self.floor).exp()
        return torch.distributions.Independent(
            torch.distributions.Normal(self(x), sigma), 1
        )

    def export(self):
        return (
            nn.utils.parameters_to_vector(self.net.parameters()).detach().cpu().numpy()
        )


@dataclass(frozen=True)
class RoadTransition:
    """1a→1b 或托盘平地→道路，只传入当前可训练的一路。"""

    flat_start_lr: float
    warmup: int = 50

    def prepare(self, batch, actor, optimizer):
        if batch < 0 or self.flat_start_lr <= 0:
            raise ValueError("road schedule")
        active = batch >= self.warmup
        if batch == 0 or batch == self.warmup:
            optimizer.zero_grad(set_to_none=True)
            actor.requires_grad_(active)
            for group in optimizer.param_groups:
                group["lr"] = self.flat_start_lr / 3 if active else 0.0
        return active  # False: run critic updates only.


def clipped(new, old, advantage, eps=0.2):
    log_ratio = new - old.detach()
    ratio = log_ratio.exp()
    a = advantage.detach()
    loss = -torch.minimum(ratio * a, ratio.clamp(1 - eps, 1 + eps) * a).mean()
    kl = (log_ratio.expm1() - log_ratio).detach().mean()
    return loss, kl


def joint_losses(chassis, tray, rollout, advantage):
    """Each entry contains the observation, sampled latent action and behavior log probability."""
    result = []
    for actor, (obs, raw, old) in zip((chassis, tray), rollout, strict=True):
        logp = actor.distribution(obs.detach()).log_prob(raw.detach())
        result.append(clipped(logp, old, advantage))
    return result


def reward(
    *,
    speed_error,
    yaw_error,
    path_error,
    lean,
    drift,
    parked,
    failure,
    saturation,
    slew,
    dt,
    ball=None,
    outward=None,
    settled=None,
    swing=None,
):
    """每拍训练用的非负分量。固定球阶段不加入球分，截断不算失败。"""

    def kernel(error, width):
        return 1 / (1 + (error / width).square())

    tracking = (
        0.65 * kernel(speed_error, 0.18)
        + 0.32 * kernel(speed_error, 1.8)
        + 0.48 * kernel(yaw_error, 0.18)
        + 0.18 * kernel(path_error, 0.12)
    )
    safety = (
        0.24
        + 0.28 * kernel(lean, 0.32)
        + 0.12 * kernel(saturation, 0.25)
        + 0.06 * kernel(slew, 0.20)
    )
    parking = 0.35 * parked * (kernel(drift, 0.01) - 1)
    if ball is None:
        score = safety + tracking + parking
    else:
        center = (
            0.44 * kernel(ball, 0.012)
            + 0.70 * kernel(ball, 0.075)
            + 0.18 * kernel(outward.relu(), 0.25)
        )
        score = (
            safety
            + 0.45 * tracking
            + parking
            + center
            + 0.15 * settled * (kernel(swing, 0.004) - 1)
        )
    return score.clamp_min(0.02) * (dt / 0.02) - 11.0 * failure
