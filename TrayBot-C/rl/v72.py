"""V7.2 全网 PPO。噪声、概率比和 KL 都使用共模、差模、俯仰、横滚坐标。"""

import json

import numpy as np
import torch
import v71_native as native
from cuda_batch import CudaBackward
from torch import nn
from v7 import ROOT, N, gae, logprob, mlp
from v71 import tracking

D = native.dim72
S = D + 36
M = 2 * S + 8
T = 256
START = (0.07, 0.12, 0.04, 0.04)
FLOOR = (0.005, 0.015, 0.002, 0.002)
MODE = ("fixed_mass", "linear_density")


def lanes(stage, seed):
    # Ten designs in every batch. The extra four lanes balance both mass modes.
    ret = []
    for i in range(N):
        j = (0, 3, 4, 7, 8)[i] if i < 5 else (i - 4) % 10
        task = 0 if i < 5 else 1 if i < 14 else 2
        ret.append(
            {
                "kind": "flat",
                "speed": 1.2,
                "seed": seed + i,
                "task": task,
                "height": 630 + 100 * ((j // 2 + stage - 1) % 5),
                "mode": MODE[j % 2],
                "sport": stage > 1 and i >= 19,
            }
        )
    return ret


def pool(specs, reuse=True):
    return native.Pool(str(ROOT), json.dumps(specs), reuse, True)


def evaluate(specs, w, probe=False):
    rows, x = native.evaluate72(str(ROOT), json.dumps(specs), w, probe)
    rows = json.loads(rows)
    for r in rows:
        if not r["valid"] or r["end"] == "numeric":
            raise RuntimeError(r)
    return rows, x


class Actor(nn.Module):
    def __init__(self, initial=START):
        super().__init__()
        self.net = mlp([D, 256, 128, 4])
        nn.init.orthogonal_(self.net[-1].weight, 0.01)
        nn.init.zeros_(self.net[-1].bias)
        self.log_std = nn.Parameter(torch.tensor(initial).log())
        self.register_buffer("floor", torch.tensor(FLOOR).log())
        p = torch.arange(D)
        s = torch.ones(D)
        for j in range(0, 150, 25):
            for k in (4, 18):
                p[j + k : j + k + 2] = p[j + k : j + k + 2].flip(0)
            s[[j + k for k in (3, 7, 9, 11, 13, 15, 17, 21, 22, 23)]] = -1
        s[[151, 153, 161]] = -1
        self.register_buffer("perm", p)
        self.register_buffer("sign", s)
        self.register_buffer("flip", torch.tensor([1.0, -1.0, 1.0, -1.0]))

    def forward(self, x):
        assert x.shape[-1] == len(self.perm)
        return 0.5 * (self.net(x) + self.net(x[:, self.perm] * self.sign) * self.flip)

    def export(self):
        return nn.utils.parameters_to_vector(self.net.parameters()).detach().cpu().numpy()


def drift_score(d):
    return 0.25 * np.exp(-abs(d) / 0.10) + 0.25 * np.exp(-((d / 0.02) ** 2))


def reward(b):
    m = b[..., M:]
    dt, end, ball, _peak, lean, v, yaw, pos, slew, change, rim, sat, spin = m[..., :13].transpose(2, 0, 1)
    still = (b[..., 152] == 0) & (b[..., 153] == 0)
    locked = b[..., 159] > 0
    # Until capture, reward settling, without treating a moving origin as zero parking error.
    motion = (
        0.20
        + 0.16 * np.exp(-lean / 0.35**2 - spin / 3)
        + 0.19 * np.exp(-ball / 0.05**2)
        + 0.12 * np.exp(-ball / 0.012**2)
        + 0.10 * tracking(v)
        + 0.29 * np.exp(-yaw / 0.65)
        + 0.24 * np.exp(-yaw / 0.105)
        + 0.075 * np.exp(-pos / 0.5**2)
    )
    rest = still * (
        0.09 * np.exp(-v / 0.035)
        + np.where(locked, drift_score(0.15 * b[..., 150]), 0.24 * np.exp(-v / 0.05))
    )
    smooth = (
        0.012 * np.tanh(slew / 0.5)
        + 0.015 * sat
        + 0.012 * np.tanh(change / 0.02)
        + still
        * (
            0.025 * np.tanh(slew / 0.1)
            + 0.02 * np.tanh(change / 0.003)
            + 0.035 * np.tanh(m[..., 18] / 0.09)
        )
    )
    return ((motion + rest - smooth) * np.where(rim > 0, 0.05, 1.0) * dt / 0.02 - 6 * (end > 1)).astype("f")


class Agent:
    def __init__(self, w=None, device="cuda", *, actor_cls=Actor, reward_fn=reward):
        self.device = device
        self.actor = actor_cls().to(device)
        self.reward_fn = reward_fn
        if w is not None:
            nn.utils.vector_to_parameters(torch.tensor(w, device=device), self.actor.net.parameters())
        self.actor_dim = self.actor.net[0].in_features
        self.critic = mlp([S, 512, 256, 128, 1]).to(device)
        self.params = list(self.actor.parameters()) + list(self.critic.parameters())
        self.opt = torch.optim.Adam(
            [
                {"params": self.actor.parameters(), "lr": 0.0003},
                {"params": self.critic.parameters(), "lr": 0.001},
            ],
            eps=1.0e-5,
            fused=device == "cuda",
        )
        self.graph = None

    def value(self, x):
        # V7.4-B tests extra Actor inputs without changing the Critic.
        if self.actor_dim != D:
            x = torch.cat((x[:, :D], x[:, self.actor_dim:]), dim=1)
        return self.critic(x)

    def backward(self, x, raw, old, adv, target):
        self.opt.zero_grad(set_to_none=True)
        std = self.actor.log_std.exp()
        ratio = (logprob(self.actor(x[:, :self.actor_dim]), raw, std) - old).exp()
        policy = -torch.minimum(adv * ratio, adv * ratio.clamp(0.8, 1.2)).mean()
        value = (self.value(x).flatten() - target).square().mean()
        (policy - 0.0005 * self.actor.log_std.sum() + value).backward()
        grad = nn.utils.clip_grad_norm_(self.actor.parameters(), 1.0)
        cg = nn.utils.clip_grad_norm_(self.critic.parameters(), 1.0)
        return torch.stack([policy.detach(), value.detach(), grad, cg])

    def update(self, b, progress, *, actor_lr=None, kl_stop=None):
        a = b.reshape(-1, b.shape[-1])

        def tensor(x):
            return torch.as_tensor(x, device=self.device)

        size = S + self.actor_dim - D
        offset = 2 * size + 8
        x = tensor(a[:, :size])
        mu, raw = tensor(a[:, 2 * size : offset]).chunk(2, dim=1)
        # Rewards use only the original observation and the trailing metrics.
        rewards = b
        if size != S:
            rewards = b[..., offset-M:].copy()
            rewards[..., :D] = b[..., :D]
        r = self.reward_fn(rewards)
        lr = 0.00008 + 0.00022 * (1 - progress) if actor_lr is None else actor_lr
        self.opt.param_groups[0]["lr"] = lr
        with torch.no_grad():
            std = self.actor.log_std.exp()
            old = logprob(mu, raw, std)
            v = (
                self.value(torch.cat((x, tensor(a[:, size : 2 * size])))).reshape(2, *r.shape).cpu().numpy()
                * 100
            )
            end = b[..., offset + 1]
            adv, ret = gae(r, end, *v, lam=0.97)
            advantage = tensor(((adv - adv.mean()) / (adv.std() + 1e-6)).flatten())
            target = tensor(ret.flatten() / 100)
            # Discounted returns bootstrap only the batch boundary and time limits.
            mc = r.copy()
            nxt = v[1, :, -1]
            for i in range(r.shape[1] - 1, -1, -1):
                nxt = mc[:, i] + 0.99 * np.where(
                    end[:, i] == 0, nxt, np.where(end[:, i] == 1, v[1, :, i], 0.0)
                )
                mc[:, i] = nxt
            ev = 1 - (mc - v[0]).var() / max(mc.var(), 1.0e-6)

        @torch.no_grad()
        def divergence():
            s = self.actor.log_std.exp()
            shift = (mu - self.actor(x[:, :self.actor_dim])).square()
            return ((s / std).log() + 0.5 * (shift + std.square()) / s.square() - 0.5).sum(-1).mean().item()

        halves = 0
        if kl_stop is not None:
            from v752 import shorten
            params = list(self.actor.parameters())
        logs = []
        for epoch in range(4):
            for idx in torch.randperm(len(x), device=self.device).chunk(4):
                args = tuple(q[idx] for q in (x, raw, old, advantage, target))
                if self.device == "cuda" and self.graph is None:
                    self.graph = CudaBackward(self.backward, self.params, args)
                loss = self.graph.replay(args) if self.graph else self.backward(*args)
                logs.append(loss.clone())
                if kl_stop is not None:
                    previous = [p.detach().clone() for p in params]
                self.opt.step()
                with torch.no_grad():
                    self.actor.log_std.clamp_(min=self.actor.floor, max=torch.zeros_like(self.actor.floor))
                if kl_stop is not None:
                    trial = divergence()
                    kl, halves = shorten(params, previous, divergence, trial)
                    if trial > kl_stop:
                        break
            if kl_stop is None:
                trial = kl = divergence()
            if trial > (0.025 if kl_stop is None else kl_stop):
                break
        s = self.actor.log_std.detach().exp()
        if not np.isfinite(kl):
            raise FloatingPointError("KL")
        pi, value, grad, cg = torch.stack(logs).mean(0).tolist()
        return dict(
            lr=lr,
            kl=kl,
            epochs=epoch + 1,
            minibatches=len(logs), trial_kl=trial, halves=halves,
            policy=pi,
            value=value,
            grad=grad,
            critic_grad=cg,
            ev=ev,
            reward=r.mean(),
            **dict(zip(("common", "diff", "pitch", "roll"), s.tolist())),
        )
