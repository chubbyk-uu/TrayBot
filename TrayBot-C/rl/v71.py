"""V7.1 直接学习四路目标。PPO 的采样和概率比都在 tanh 之前计算。"""

import json
import numpy as np
import torch
from torch import nn
import v71_native as native
from v7 import D, ROOT, N, Policy, mlp, logprob, gae
from cuda_batch import CudaBackward

S = native.state
M = 2 * S + 8
SCALE = np.asarray(native.scale, dtype="f")
START = (0.10, 0.04, 0.04)
FLOOR = (0.005, 0.002, 0.002)


class Actor(Policy):
    def __init__(self):
        super().__init__()
        self.register_buffer("floor", torch.tensor(FLOOR).log())
        with torch.no_grad():
            self.log_std.copy_(torch.tensor(START).log())

    def forward(self, x):
        assert x.shape[-1] == D
        a = self.net(x)
        b = self.net(x[:, self.perm] * self.sign)
        return 0.5 * (a + b[:, self.swap] * self.flip)

    def std(self):
        return self.log_std.exp()[self.axes]

    def export(self):
        # Fold the unit conversion into the last affine map for the unmodified V7 evaluator.
        w = self.flat()
        w[-516:-4].reshape(4, 128)[:] *= SCALE[:, None]
        w[-4:] *= SCALE
        return w


def pool(specs, reuse=True):
    return native.Pool(str(ROOT), json.dumps(specs), reuse)


def tracking(v):
    return 2.4 * np.exp(-v / 1.8) + 1.4 * np.exp(-v / 0.55) + 1.55 * np.exp(-v / 0.12)


def reward(b):
    dt, end, ball, peak, lean, v, yaw, pos, slew, change, rim, sat, spin, tray, *_ = b[..., M:].transpose(
        2, 0, 1
    )
    still = (b[..., 152] == 0) & (b[..., 153] == 0)
    jitter = b[..., M + 18]
    base = (
        1.0
        + 1.2 * np.exp(-lean / 0.18**2 - spin / 2)
        + 1.25 * np.exp(-ball / 0.05**2)
        + 0.65 * np.exp(-ball / 0.012**2)
        + 0.4 * np.exp(-tray / 0.15**2)
        + tracking(v)
        + 1.25 * np.exp(-yaw / 0.35)
        + 0.5 * np.exp(-yaw / 0.08)
        + 0.65 * np.exp(-pos / 0.5**2)
        + still * (0.7 * np.exp(-v / 0.035) + 0.45 * np.exp(-((b[..., 150] * 3) ** 2)))
    )
    cost = (
        0.08 * np.tanh(slew / 0.5)
        + 0.05 * sat
        + 0.1 * np.tanh(change / 0.02)
        + still
        * (0.15 * np.tanh(slew / 0.1) + 0.14 * np.tanh(change / 0.003) + 0.20 * np.tanh(jitter / 0.09))
    )
    return ((base - cost) * np.where(rim > 0, 0.05, 1.0) * dt / 0.02 - 35 * (end > 1)).astype("f")


class Agent:
    def __init__(self, weights=None, device="cuda"):
        self.device = device
        self.actor = Actor().to(device)
        if weights is not None:
            nn.utils.vector_to_parameters(torch.tensor(weights, device=device), self.actor.net.parameters())
        self.critic = mlp([S, 512, 256, 128, 1]).to(device)
        self.opt = torch.optim.Adam(
            [
                dict(params=self.actor.parameters(), lr=3e-4),
                dict(params=self.critic.parameters(), lr=0.001),
            ],
            eps=1e-5,
            fused=device == "cuda",
        )
        self.params = list(self.actor.parameters()) + list(self.critic.parameters())
        self.graph = None

    def backward(self, x, raw, old, adv, target):
        self.opt.zero_grad(set_to_none=True)
        std = self.actor.std()
        ratio = (logprob(self.actor(x[:, :D]), raw, std) - old).exp()
        loss = -torch.minimum(ratio * adv, ratio.clamp(0.8, 1.2) * adv).mean()
        value = (self.critic(x).flatten() - target).square().mean()
        (loss - 0.0005 * std.log().sum() + value).backward()
        grad = nn.utils.clip_grad_norm_(self.actor.parameters(), 1.0)
        nn.utils.clip_grad_norm_(self.critic.parameters(), 1.0)
        return torch.stack([loss.detach(), value.detach(), grad])

    def update(self, b, progress):
        tensor = lambda x: torch.as_tensor(x, device=self.device)
        a = b.reshape(-1, b.shape[-1])
        x = tensor(a[:, :S])
        mu, raw = tensor(a[:, 2 * S : M]).chunk(2, dim=1)
        r = reward(b)
        with torch.no_grad():
            std = self.actor.std()
            old = logprob(mu, raw, std)
            v = (
                self.critic(torch.cat((x, tensor(a[:, S : 2 * S])))).reshape(2, *r.shape).cpu().numpy()
                * 100
            )
            adv, ret = gae(r, b[..., M + 1], *v)
            advantage = tensor(((adv - adv.mean()) / (adv.std() + 1e-6)).flatten())
            target = tensor(ret.flatten() / 100)
        logs = []
        group = self.opt.param_groups[0]
        lr = group["lr"]
        for epoch in range(4):
            for ix in torch.randperm(len(x), device=self.device).chunk(4):
                args = tuple(q[ix] for q in (x, raw, old, advantage, target))
                if self.device == "cuda" and self.graph is None:
                    self.graph = CudaBackward(self.backward, self.params, args)
                loss = self.graph.replay(args) if self.graph else self.backward(*args)
                logs.append(loss.clone())
                self.opt.step()
                with torch.no_grad():
                    self.actor.log_std.clamp_(min=self.actor.floor, max=torch.zeros_like(self.actor.floor))
            with torch.no_grad():
                s = self.actor.std()
                kl = (
                    (
                        (s / std).log()
                        + 0.5 * ((mu - self.actor(x[:, :D])).square() + std.square()) / s.square()
                        - 0.5
                    )
                    .sum(-1)
                    .mean()
                    .item()
                )
            if kl > 0.025:
                break
        if not np.isfinite(kl):
            raise FloatingPointError("PPO KL")
        # Anneal the ceiling. Back off earlier if a single epoch exceeds the trust region.
        group["lr"] = float(
            np.clip(
                lr * (0.65 if kl > 0.025 else 1.1 if kl < 0.006 else 1), 1.0e-6, 3.0e-4 - 2.0e-4 * progress
            )
        )
        pi, value, grad = torch.stack(logs).mean(0).tolist()
        return dict(
            kl=kl,
            lr=lr,
            epochs=epoch + 1,
            policy=pi,
            value=value,
            grad=grad,
            reward=float(r.mean()),
            wheel=s[0].item(),
            pitch=s[2].item(),
            roll=s[3].item(),
        )
