"""V8-4 行驶和驻车双分支 SAC。冻结的底盘只负责提供当前轮速增量。"""

from copy import deepcopy

import numpy as np
import torch
import v8_sac as sac
import v8r
from torch import nn
from v76pure_reward import score
from v76pure_sample import inputs, metrics

SEED = 2_021_000_000
TOTAL = 4900
WARM, UPDATES, SIZE = 8, 48, 1024
CAPACITY = 512 * 1024
STATE = 200 + 38
A = STATE * 2
R = A + 2
TAG = R + 4
RAW = TAG + 6
QUIET = (0.0025, 0.0025, 0.012, 0.012)
COLD = (0.015, 0.015, 0.070, 0.070)
CRUISE = (0.006, 0.006, 0.030, 0.030)


def bounds(batch):
    t = np.clip((batch - 1200) / 2700, 0.0, 1.0)
    return np.r_[np.log(QUIET), (1 - t) * np.log(COLD) + t * np.log(CRUISE)].astype("f")


class Split(nn.Module):
    def __init__(self):
        super().__init__()
        self.drive = sac.Policy(tray=True)
        self.park = sac.Policy(tray=True)

    def parameters_at(self, x, g, b):
        moving = self.drive.parameters_at(x, g, b)
        latched = self.park.parameters_at(x, g, b)
        return tuple(torch.where(x[..., 199:200] > 0.5, p, d) for d, p in zip(moving, latched))

    draw = sac.Policy.draw

    def native(self):
        return tuple(
            np.concatenate(parts) for parts in zip(self.drive.native(), self.park.native())
        )


class Replay(v8r.Replay):
    width = RAW + 3


def pack(rows, extra, batch):
    if extra.shape[-1] != 204:
        raise ValueError("missing pre-reset tray observation")
    x, m = inputs(rows), metrics(rows)
    s, nxt, raw = sac.transition(rows, extra, free=True)
    lp = sac.log_prob(*map(torch.from_numpy, (raw, x["mean"][..., 2:], np.log(extra[..., 2:4]))))
    data = np.empty((*raw.shape[:2], Replay.width), "f")
    data[..., :STATE], data[..., STATE:A] = s, nxt
    data[..., A:R] = np.tanh(0.5 * raw)
    data[..., R], data[..., R + 1] = score(rows, free=True), m["end"]
    data[..., R + 2 : TAG] = extra[..., :2]
    data[..., TAG] = batch
    data[..., TAG + 1] = np.arange(len(rows))[:, None]
    for j, key in enumerate(("episode", "age", "dt", "parked"), 2):
        data[..., TAG + j] = m[key]
    data[..., RAW:-1] = raw
    data[..., -1] = lp.numpy()
    return data.reshape(-1, Replay.width)


class TrayQ(sac.Twin):
    def forward(self, state, action):
        # 0.05 normalized target is 0.024 rad, comparable to early exploration.
        return super().forward(state, action * 20.0)


class SAC(v8r.SAC):
    critic_type = TrayQ
    policy_type = Split
    obs = 200
    state_size = STATE
    raw_offset = RAW

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.weight = torch.ones((), device=self.lr.device)
        self.before = deepcopy(self.actor).requires_grad_(False)

    def policy_loss(self, state, g, mu, ls, objective):
        # KL from this update to the sampler at the start of the same batch.
        old, scale = self.before.parameters_at(state, g, self.b)
        kl = (
            scale
            - ls
            + 0.5 * ((2 * (ls - scale)).exp() + ((mu - old) * (-scale).exp()).square() - 1)
        )
        return (objective + self.weight * kl.sum(-1)).mean()

    def schedule(self, batch):
        self.before.load_state_dict(self.actor.state_dict())
        self.weight.fill_(np.interp(batch, [1, 300, 1200], [0.50, 0.15, 0.04]))
        lr = sac.rates(batch, TOTAL)
        lr[0] *= np.interp(batch, [1, 300], [0.10, 0.40])
        self.lr.copy_(torch.from_numpy(lr))
        self.b.copy_(torch.from_numpy(bounds(batch)))
