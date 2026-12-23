"""只在训练器和计分器中读特权列。原生推理只读历史观测。"""

from pathlib import Path
import numpy as np
import torch
from torch import nn
import v7_native as native
from cuda_batch import CudaBackward

ROOT = Path(__file__).resolve().parents[1]
D = native.dim
S = D + native.priv
GAINS = (1.0, 32.0, 0.9)
SEED = 140000000
N = 24
T = 128


def pool(n=N, train=True, half=False, reuse=True):
    return native.Pool(str(ROOT), n, SEED, half, train, reuse, GAINS)


def init(seed=SEED):
    torch.manual_seed(seed)
    torch.set_num_threads(1)
    torch.backends.cuda.matmul.allow_tf32 = False


def mlp(size):
    return nn.Sequential(
        *[
            m
            for i, (a, b) in enumerate(zip(size, size[1:]))
            for m in ([nn.Linear(a, b), nn.ELU()] if i < len(size) - 2 else [nn.Linear(a, b)])
        ]
    )


class Policy(nn.Module):
    def __init__(self, deep=False):
        super().__init__()
        self.deep = deep
        self.net = mlp([D, 256] + ([256] if deep else []) + [128, 4])
        nn.init.orthogonal_(self.net[-1].weight, 0.01)
        nn.init.zeros_(self.net[-1].bias)
        self.log_std = nn.Parameter(torch.full((3,), np.log(0.6), dtype=torch.float32))
        perm = torch.arange(D)
        sign = torch.ones(D)
        for i in range(0, 150, 25):
            for k in (4, 18):
                perm[i + k : i + k + 2] = torch.tensor([i + k + 1, i + k])
            sign[[i + j for j in (3, 7, 9, 11, 13, 15, 17, 21, 22, 23)]] = -1
        sign[[151, 153]] = -1
        self.register_buffer("perm", perm)
        self.register_buffer("swap", torch.tensor([1, 0, 2, 3]))
        self.register_buffer("axes", torch.tensor([0, 0, 1, 2]))
        self.register_buffer("sign", sign)
        self.register_buffer("flip", torch.tensor([1.0, 1.0, 1.0, -1.0]))

    def forward(self, x):
        assert x.shape[-1] == D
        a, b = self.net(torch.cat([x, x[:, self.perm] * self.sign])).chunk(2)
        return (a + b[:, self.swap] * self.flip) * 0.5

    def std(self):
        return self.log_std.exp().clamp(0.05, 1.0)[self.axes]

    def flat(self):
        return nn.utils.parameters_to_vector(self.net.parameters()).detach().cpu().numpy()


def reward(m, path_error=None):
    # dt, end, ball², peak, tilt², speed MAE, yaw MAE, position²,
    # torque change, power, rim fraction, saturation, angular speed², tray angle²
    dt, end, ball, peak, lean, speed, yaw, pos, slew, power, rim, sat, spin, tray = m[..., :14].transpose(
        2, 0, 1
    )

    def kernel(cost):
        return np.exp(-cost)

    path = pos if path_error is None else path_error**2
    progress = kernel(path / 0.15**2)
    positive = (
        0.38
        + 1.25 * kernel(lean / 0.09**2 + spin / 1.8**2)
        + 1.1 * kernel(ball / 0.060**2)
        + 0.65 * kernel(ball / 0.014**2)
        + 0.35 * kernel((peak / 0.12) ** 4)
        + 0.72 * kernel((speed / 0.28) ** 2)
        + 0.32 * kernel((yaw / 0.6) ** 2)
        + 0.42 * progress
        + 0.35 * kernel(tray / 0.12**2)
    )
    penalties = 0.09 * np.tanh(slew / 0.35) + 0.03 * np.tanh(power / 12) + 0.08 * sat
    rate = (positive - penalties) * np.where(rim > 0, 0.05, 1.0)
    return (rate * dt / 0.02 - 25 * ((end > 1) & (dt > 0))).astype("f")


def gae(r, end, v, next_v, gamma=0.99, lam=0.95):
    # Next values are taken before resetting the simulator, including at time limits.
    delta = r + gamma * next_v * (end <= 1) - v
    a = delta.copy()
    for j in range(a.shape[1] - 2, -1, -1):
        a[:, j] += gamma * lam * (end[:, j] == 0) * a[:, j + 1]
    return a, a + v


def logprob(mu, raw, std):
    return (-0.5 * ((raw - mu) / std).square() - std.log()).sum(-1)


class PPO:
    def __init__(self, device="cuda", graph=True):
        self.d = device
        self.actor = Policy().to(device)
        self.value = mlp([S, 512, 256, 128, 1]).to(device)
        self.opt = torch.optim.Adam(
            [dict(params=self.actor.parameters(), lr=3e-4), dict(params=self.value.parameters(), lr=0.001)],
            eps=1e-5,
            fused=device == "cuda",
        )
        self.params = list(self.actor.parameters()) + list(self.value.parameters())
        self.graph = None
        self.capture = graph and device == "cuda"

    def backward(self, x, raw, old, adv, ret):
        self.opt.zero_grad(set_to_none=True)
        mu = self.actor(x[:, :D])
        std = self.actor.std()
        ratio = (logprob(mu, raw, std) - old).exp()
        policy = -torch.minimum(adv * ratio, adv * ratio.clamp(0.8, 1.2)).mean()
        error = self.value(x).flatten() - ret
        value = error.square().mean()
        (policy - 0.002 * std.log().sum() + value).backward()
        grad = nn.utils.clip_grad_norm_(self.actor.parameters(), 1.0)
        nn.utils.clip_grad_norm_(self.value.parameters(), 1.0)
        return torch.stack([policy.detach(), value.detach(), grad])

    def update(self, b):
        def tensor(x):
            return torch.as_tensor(np.ascontiguousarray(x), device=self.d)

        a = b.reshape(-1, b.shape[-1])
        cur = tensor(a[:, :S])
        mu, raw = tensor(a[:, 2 * S : 2 * S + 8]).chunk(2, dim=1)
        m = b[:, :, 2 * S + 8 :]
        r = reward(m)
        with torch.no_grad():
            std = self.actor.std()
            old = logprob(mu, raw, std)
            # Scale returns consistently in both the regression and bootstrap.
            v = (
                self.value(torch.cat([cur, tensor(a[:, S : 2 * S])])).reshape(2, *r.shape).cpu().numpy()
                * 100
            )
            adv, ret = gae(r, m[:, :, 1], *v)
            advantage = tensor(((adv - adv.mean()) / (adv.std() + 1e-6)).ravel())
            target = tensor(ret.ravel() / 100)
        logs = []
        for epoch in range(4):
            for idx in torch.randperm(len(cur), device=self.d).chunk(4):
                args = tuple(v[idx] for v in (cur, raw, old, advantage, target))
                if self.capture and self.graph is None:
                    self.graph = CudaBackward(self.backward, self.params, args)
                loss = self.graph.replay(args) if self.capture else self.backward(*args)
                logs.append(loss.clone())
                self.opt.step()
                self.actor.log_std.data.clamp_(np.log(0.05), 0)
            with torch.no_grad():
                s = self.actor.std()
                kl = (
                    (
                        (s / std).log()
                        + 0.5 * ((mu - self.actor(cur[:, :D])).square() + std.square()) / s.square()
                        - 0.5
                    )
                    .sum(-1)
                    .mean()
                    .item()
                )
            if kl > 0.025:
                break
        lr = self.opt.param_groups[0]["lr"]
        self.opt.param_groups[0]["lr"] = float(
            np.clip(lr * (0.75 if kl > 0.025 else 1.08 if kl < 0.006 else 1), 1e-5, 6e-4)
        )
        policy, value, grad = torch.stack(logs).mean(0).tolist()
        metrics = dict(
            kl=kl,
            lr=lr,
            epochs=epoch + 1,
            policy=policy,
            value=value,
            grad=grad,
            reward=float(r.mean()),
            **dict(zip(["wheel", "pitch", "roll"], s.tolist()[1:])),
        )
        if not np.isfinite(list(metrics.values())).all():
            raise ValueError(metrics)
        return metrics
