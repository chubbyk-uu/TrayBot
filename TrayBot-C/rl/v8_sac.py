"""V8 的连续动作分布、回放记录和双 Q。只部署均值网络。"""

import math
from copy import deepcopy

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from v8_course import TOTAL
from v76 import Actor
from v76pure_reward import terms
from v76pure_sample import EMPTY, STATE, inputs, metrics, truncate

OBS = 134
GAMMA = 0.99
TAU = 0.005
EMA = 1 / 64
# Each regime has two latent standard deviations, not a torque cap.
# Tuple order within a pair is common, differential.
QUIET = (0.006, 0.008, 0.016, 0.024)
COLD = (0.032, 0.050, 0.24, 0.36)
CRUISE = (0.012, 0.020, 0.075, 0.105)
SIGMA_FRACTION = 0.68
HT_FRACTION = 0.65


def rates(batch, total=TOTAL):
    t = np.clip((batch - 0.6 * total) / (0.4 * total), 0.0, 1.0)
    f = 0.6 + 0.4 * math.cos(math.pi * t)
    return np.array([1e-4, 3e-4, 1e-4], dtype="f") * f


def bounds(batch, quiet=QUIET):
    # Logarithmic ramp. As with Joint, reach the final range before the last quarter.
    f = np.clip((batch - 1500) / 6500, 0.0, 1.0)
    driving = (1 - f) * np.log(COLD) + f * np.log(CRUISE)
    return np.r_[np.log(quiet), driving].astype("f")


def log_prob(raw, mu, log_std):
    z = 0.5 * raw
    jac = -math.log(2.0) + 2.0 * (math.log(2.0) - z - F.softplus(-2.0 * z))
    normal = -0.5 * ((raw - mu) * (-log_std).exp()).square() - log_std - 0.5 * math.log(2 * math.pi)
    return (normal - jac).sum(-1)


def limits(g, b):
    # g is the pre-action motion factor from the actual arrived command and sensors.
    pair = torch.lerp(b[:4], b[4:], g.unsqueeze(-1))
    return pair[..., :2], pair[..., 2:]


def entropy_target(g, b):
    lo, hi = limits(g, b)
    # Gaussian entropy including the 0.5 factor, with the first tanh correction.
    s = torch.lerp(lo, hi, HT_FRACTION)
    return (s + (0.5 * math.log(2 * math.pi * math.e) - math.log(2.0)) - 0.25 * (2 * s).exp()).sum(-1)


class Policy(Actor):
    def __init__(self, tray=False):
        super().__init__(tray)
        # Match the random initialization convention of the paired PPO mean.
        nn.init.orthogonal_(self.net[-1].weight, 0.01)
        nn.init.zeros_(self.net[-1].bias)
        del self.log_std
        self.spread = nn.Linear(128, 2)
        nn.init.zeros_(self.spread.weight)
        nn.init.constant_(self.spread.bias, math.log(SIGMA_FRACTION / (1 - SIGMA_FRACTION)))

    def parameters_at(self, x, g, b):
        x2 = torch.cat((x, x[..., self.perm] * self.sign), dim=0)
        hidden = self.net[:-1](x2)
        mu, mirror = self.net[-1](hidden).chunk(2, dim=0)
        h, k = self.spread(hidden).chunk(2, dim=0)
        lo, hi = limits(g, b)
        return 0.5 * (mu + mirror * self.parity), torch.lerp(lo, hi, (0.5 * (h + k)).sigmoid())

    def draw(self, x, g, b, noise):
        mu, ls = self.parameters_at(x, g, b)
        raw = mu + ls.exp() * noise
        return (0.5 * raw).tanh(), log_prob(raw, mu, ls), mu, ls

    @torch.no_grad()
    def native(self):
        # The native sampler reuses the existing Eigen MLP layout for both heads.
        raw = self.export()
        head = nn.utils.parameters_to_vector(self.spread.parameters()).cpu().numpy()
        return raw, np.concatenate((raw[: -len(head)], head))


def sample(pool, weights, normal, b, bank_end=False, frozen=None):
    mean, spread = weights
    if pool.fixed != (frozen is None):
        raise ValueError("SAC drive and tray fixtures differ")
    drive, tray = (mean, EMPTY) if pool.fixed else (frozen, mean)
    rows, extra = pool.native.sac_sample(drive, tray, normal, spread, b)
    return truncate(rows, bank_end), extra


def transition(rows, extra, free=False):
    x = inputs(rows)
    if free:
        state = np.concatenate((x["tray"], x["state"][..., OBS:]), axis=-1)
        nxt = np.concatenate((extra[..., 4:], x["following"][..., OBS:]), axis=-1)
        raw = x["action"][..., 2:]
    else:
        state, nxt = x["state"], x["following"]
        raw = x["action"][..., :2]
    return state, nxt, raw


# Training-only metadata stay outside the Q network. Feature columns:
# state, next state, two normalized actions, reward, end, g, g', then diagnostics.
A = STATE * 2
R = A + 2
LABELS = ("alive", "speed", "yaw", "path", "attitude", "smooth", "park")
TAG = R + 4
PHYSICAL = TAG + 6 + len(LABELS)
WIDTH = PHYSICAL + 6


def pack(rows, extra, batch):
    if extra.shape[-1] != 4:
        raise ValueError("fixed ball records only")
    m = metrics(rows)
    s, nxt, raw = transition(rows, extra)
    p = terms(m)
    r = sum(p.values()) * (m["dt"] / 0.02) - 11.0 * (m["end"] > 1)
    out = np.empty((*r.shape, WIDTH), "f")
    out[..., :STATE], out[..., STATE:A] = s, nxt
    out[..., A:R] = np.tanh(0.5 * raw)
    out[..., R], out[..., R + 1] = r, m["end"]
    out[..., R + 2 : R + 4] = extra[..., :2]
    out[..., TAG] = batch
    out[..., TAG + 1] = np.arange(len(rows))[:, None]
    for j, key in enumerate(("episode", "age", "dt", "parked"), 2):
        out[..., TAG + j] = m[key]
    for j, key in enumerate(LABELS, 6):
        out[..., TAG + j] = p[key]
    x = inputs(rows)
    out[..., PHYSICAL : PHYSICAL + 2] = x["wheel"]
    out[..., PHYSICAL + 2 :] = x["target"]
    return out.reshape(-1, WIDTH)


class Replay:
    width = WIDTH

    def __init__(self, capacity=2_000_000, device="cuda"):
        self.data = torch.empty((capacity, self.width), dtype=torch.float32, device=device)
        self.count = self.cursor = 0
        self.buffers = []
        self.turn = 0

    def add(self, transitions):
        n = len(transitions)
        if not 0 < n <= len(self.data) or not np.isfinite(transitions).all():
            raise ValueError("invalid replay insertion")
        x = torch.from_numpy(transitions)
        if self.data.is_cuda:
            if len(self.buffers) < 2:
                self.buffers.append((torch.empty_like(x, pin_memory=True), torch.cuda.Event()))
            buf, event = self.buffers[self.turn]
            event.synchronize()
            buf.copy_(x)
            x = buf
            self.turn ^= 1
        k = min(n, len(self.data) - self.cursor)
        self.data[self.cursor : self.cursor + k].copy_(x[:k], non_blocking=True)
        if k < n:
            self.data[: n - k].copy_(x[k:], non_blocking=True)
        if self.data.is_cuda:
            event.record()
        self.count = min(len(self.data), self.count + n)
        self.cursor = (self.cursor + n) % len(self.data)

    def draw(self, size):
        idx = torch.randint(self.count, (size,), device=self.data.device)
        return self.data.index_select(0, idx)


def critic(size=STATE, norm=True):
    layers = []
    last = size + 2
    for width in (512, 256, 128):
        layers.append(nn.Linear(last, width))
        if norm:
            layers.append(nn.LayerNorm(width))
        layers.append(nn.ELU())
        last = width
    layers.append(nn.Linear(last, 1))
    return nn.Sequential(*layers)


def bootstrap(reward, end, q, lp, alpha):
    return reward + torch.where(end <= 1, GAMMA * (q - alpha * lp), 0.0)


class Twin(nn.Module):
    def __init__(self, norm=True, size=STATE):
        super().__init__()
        self.one = critic(size, norm)
        self.two = critic(size, norm)

    def forward(self, state, action):
        x = torch.cat((state, action), dim=-1)
        return self.one(x).flatten(), self.two(x).flatten()


STAT = (
    "q_loss",
    "pi_loss",
    "alpha",
    "entropy",
    "h_target",
    "q",
    "q_gap",
    "td",
    "q_abs_max",
    "td_max",
    "actor_grad",
    "q_grad",
    "mu_abs",
    "sigma_c",
    "sigma_d",
    "old_batches",
    "parked_frac",
    "entropy_quiet",
    "entropy_drive",
    "action_95",
    "target_max",
    "temp_grad",
)


class SAC:
    """Twin Q, reparameterized actor and scalar log temperature. One step of each per draw."""

    stat = STAT
    draws = 2
    alpha_shape = ()
    policy_type = Policy
    obs = OBS
    critic_type = Twin
    state_size = STATE

    def __init__(self, norm=True, device="cuda", graph=True):
        self.actor = self.policy_type().to(device)
        self.q = self.critic_type(norm, self.state_size).to(device)
        self.target = deepcopy(self.q).requires_grad_(False)
        self.log_alpha = nn.Parameter(torch.full(self.alpha_shape, math.log(0.02), device=device))
        self.lr = torch.tensor(rates(1), device=device)
        self.params = [list(self.actor.parameters()), list(self.q.parameters()), [self.log_alpha]]
        self.optim = [
            torch.optim.Adam(
                p, lr=self.lr[i], eps=1e-6, fused=device == "cuda", capturable=device == "cuda"
            )
            for i, p in enumerate(self.params)
        ]
        self.updates = 0
        # The training counter survives restore, cuBLAS initialization does not.
        self.eager_remaining = 3
        self.graph = None
        self.capture = graph and device == "cuda"
        self.b = torch.tensor(bounds(1), device=device)

    def temperature(self, g):
        return self.log_alpha.detach().exp()

    def entropy_cost(self, g, lp):
        return self.temperature(g) * lp

    def dual(self, g, error):
        return -(self.log_alpha * error).mean()

    def diagnostics(self, g, error, aux, qnorm, pnorm):
        return ()

    @torch.no_grad()
    def target_loss(self, x, eps):
        nxt, ng = x[:, STATE:A], x[:, R + 3]
        na, nlp, _, _ = self.actor.draw(nxt[:, :OBS], ng, self.b, eps[0])
        q1, q2 = self.target(nxt, na)
        y = bootstrap(x[:, R], x[:, R + 1], torch.minimum(q1, q2), nlp, self.temperature(ng))
        return x, y, ()

    def loss(self, q1, q2, y):
        return 0.5 * ((q1 - y).square() + (q2 - y).square()).mean()

    def policy_loss(self, state, g, mu, ls, objective):
        return objective.mean()

    def step(self, x, eps):
        for opt in self.optim:
            opt.zero_grad(set_to_none=True)
        x, y, aux = self.target_loss(x, eps)
        action = 2 * self.state_size
        tag = action + 6
        s, a, g = x[:, :self.state_size], x[:, action:action + 2], x[:, action + 4]
        alpha = self.temperature(g)
        q1, q2 = self.q(s, a)
        loss = self.loss(q1, q2, y)
        loss.backward()
        qnorm = nn.utils.clip_grad_norm_(self.params[1], 10.0)
        self.optim[1].step()
        self.q.requires_grad_(False)
        pi, lp, mu, ls = self.actor.draw(s[:, :self.obs], g, self.b, eps[-1])
        p, q = self.q(s, pi)
        pg = self.policy_loss(s[:, :self.obs], g, mu, ls, alpha * lp - torch.minimum(p, q))
        pg.backward()
        self.q.requires_grad_(True)
        pnorm = nn.utils.clip_grad_norm_(self.params[0], 1.0)
        self.optim[0].step()
        target = entropy_target(g, self.b)
        error = lp.detach() + target
        temp = self.dual(g, error)
        temp.backward()
        self.optim[2].step()
        with torch.no_grad():
            self.log_alpha.clamp_(math.log(1e-4), math.log(0.15))
            torch._foreach_lerp_(list(self.target.parameters()), self.params[1], TAU)
            td = (q1 - y).abs()
            quiet, drive = g < 0.01, g > 0.99
            return torch.stack(
                (
                    loss,
                    pg,
                    alpha.mean(),
                    -lp.mean(),
                    target.mean(),
                    q1.mean(),
                    (q1 - q2).abs().mean(),
                    td.mean(),
                    q1.abs().max(),
                    td.max(),
                    pnorm,
                    qnorm,
                    mu.abs().mean(),
                    *ls.exp().mean(0).unbind(),
                    x[:, tag].mean(),
                    x[:, tag + 5].mean(),
                    -(quiet * lp).sum() / quiet.sum().clamp_min(1),
                    -(drive * lp).sum() / drive.sum().clamp_min(1),
                    (pi.abs() > 0.95).float().mean(),
                    y.abs().max(),
                    self.log_alpha.grad.abs().mean(),
                    *self.diagnostics(g, error, aux, qnorm, pnorm),
                )
            )

    def learn(self, x, eps):
        # Three real updates initialize Adam and the CUDA libraries. Capture itself
        # does not execute an update. No warm-up draws are discarded.
        self.updates += 1
        if not self.capture:
            return self.step(x, eps)
        if self.eager_remaining:
            self.eager_remaining -= 1
            return self.step(x, eps)
        if self.graph is None:
            self.gx, self.geps = torch.empty_like(x), torch.empty_like(eps)
            self.graph = torch.cuda.CUDAGraph()
            with torch.cuda.graph(self.graph):
                self.gv = self.step(self.gx, self.geps)
        self.gx.copy_(x)
        self.geps.copy_(eps)
        self.graph.replay()
        return self.gv.clone()

    def schedule(self, batch):
        self.lr.copy_(torch.from_numpy(rates(batch)))
        self.b.copy_(torch.from_numpy(bounds(batch)))

    def update(self, replay, batch, updates, size):
        self.schedule(batch)
        results = []
        for _ in range(updates):
            x = replay.draw(size)
            eps = torch.randn((self.draws, size, 2), device=x.device)
            results.append(self.learn(x, eps))
        trace = torch.stack(results)
        if not torch.isfinite(trace).all().item():
            raise FloatingPointError("nonfinite SAC loss, gradient or prediction")
        vals = trace.mean(0).tolist()
        report = dict(zip(self.stat, vals, strict=True))
        for key in ("q_abs_max", "td_max", "target_max"):
            report[key] = trace[:, STAT.index(key)].max().item()
        report["old_batches"] = batch - report["old_batches"]
        return report

    def checkpoint(self):
        return dict(
            actor=self.actor.state_dict(),
            q=self.q.state_dict(),
            target=self.target.state_dict(),
            log_alpha=self.log_alpha.detach(),
            optim=[o.state_dict() for o in self.optim],
            updates=self.updates,
            lr=self.lr,
            bounds=self.b,
        )
