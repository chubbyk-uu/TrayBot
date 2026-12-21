"""V3-C 左右对称残差策略和训练专用价值网络。"""
import math

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from batch_c import CHANNELS, HIDDEN, INPUTS, PRIV, native
from ppo import advantages, export

# A fixed value scale keeps the meaning of old predictions across updates.
VALUE_UNIT = 10.


class SymmetricMLP(nn.Module):
    def __init__(self, critic=False):
        super().__init__()
        self.critic = critic
        size = INPUTS + (PRIV if critic else 0)
        h = 256 if critic else HIDDEN
        self.net = nn.Sequential(nn.Linear(size, h), nn.Tanh(), nn.Linear(h, h), nn.Tanh(),
                                 nn.Linear(h, 1 if critic else 4))
        nn.init.zeros_(self.net[-1].weight)
        nn.init.zeros_(self.net[-1].bias)
        order = torch.arange(size)
        signs = torch.ones(size)
        for i in range(0, INPUTS, CHANNELS):
            for j in (*native.odd, *native.c_odd):
                signs[i+j] = -1
            for j in native.c_swaps:
                order[i+j:i+j+2] = torch.tensor([i+j+1, i+j])
        if critic:
            # True ball y/vy, obstacle side, roll and yaw change sign.
            signs[INPUTS:][[1, 3, 12, 18, 21]] = -1
            order[INPUTS+4:INPUTS+8] = INPUTS + torch.tensor([5, 4, 7, 6])
        self.register_buffer("order", order)
        self.register_buffer("signs", signs)
        self.register_buffer("directions", torch.tensor([1., 1., 1., -1.]))

    def reflect(self, x):
        return x.index_select(-1, self.order) * self.signs

    def forward(self, x):
        y, z = self.net(x), self.net(self.reflect(x))
        if self.critic:
            return .5 * (y + z).squeeze(-1)
        return .5 * (y + z[..., [1, 0, 2, 3]] * self.directions)


def reward(batch, caps):
    """All terms use actual elapsed seconds. Short episodes never use the acceptance clock."""
    speed, excess, yaw, ball2, outside, lean2, vel2, peak, dt, gain, _ = batch.cost.transpose(2, 0, 1)
    tracking = 6*speed + 18*excess + 3*yaw
    balance = ball2/.025**2 + 3*outside/.05**2 + .25*lean2/.25**2 + .12*vel2/.5**2
    normalized = batch.delta / np.maximum(np.asarray(caps, np.float32), 1e-6)
    motion = np.diff(normalized, axis=1, prepend=np.zeros_like(normalized[:, :1]))
    effort = (1. + 5.*(1.-gain)) * np.square(normalized).sum(-1) + .4*np.square(motion).sum(-1)
    # Bounded, positive running reward. The only cumulative distance penalty
    # is a peak increment; even losing the ball cannot save the failure charge.
    r = 6*dt / (1 + (tracking + balance + effort)/6) - 20*peak
    last = batch.mask.sum(1)-1
    complete = np.array([m["road"]["covered"] or m["road"]["kind"] == "flat" for m in batch.metrics])
    r[np.arange(len(last)), last] += np.where(batch.failed, -50., 2.+3.*complete)
    return np.where(batch.mask, r, 0.).astype(np.float32)


def log_prob(x, mu, std):
    # The tanh and the state-dependent actuator scale are identical when
    # evaluating old and new densities on the same latent sample.
    return (-.5*((x-mu)/std).square()-std.log()).sum(-1)


class Agent:
    def __init__(self, device):
        self.device = device
        self.actor = SymmetricMLP().to(device)
        self.critic = SymmetricMLP(critic=True).to(device)
        self.log_std = nn.Parameter(torch.full((3,), math.log(.15), device=device))
        self.optim = torch.optim.Adam([
            dict(params=[*self.actor.parameters(), self.log_std], lr=1e-4),
            dict(params=self.critic.parameters(), lr=5e-4)], eps=1e-5)

    def std(self):
        return self.log_std.exp()[[0, 0, 1, 2]]

    def sigma(self):
        return self.std().detach().cpu().numpy()

    def update(self, batch, caps):
        mask = batch.mask
        def tensor(x):
            return torch.from_numpy(x[mask]).to(self.device)
        obs, priv, old, raw = map(tensor, (batch.obs, batch.priv, batch.mean, batch.raw))
        states = torch.cat((obs, priv), -1)
        rewards = reward(batch, caps)
        with torch.no_grad():
            old_sigma = self.std()
            log_old = log_prob(raw, old, old_sigma)
            diff = (self.actor(obs)-old).abs().max().item()
            if not diff < 2e-5:
                raise RuntimeError(f"native actor disagreement {diff}")
            values = np.zeros_like(rewards)
            values[mask] = self.critic(states).cpu().numpy() * VALUE_UNIT
        factor = 100/batch.hz
        adv, target = advantages(rewards, values, mask, gamma=.995**factor, lam=.96**factor)
        weight = tensor(adv)
        weight = (weight-weight.mean())/weight.std().clamp_min(1e-6)
        target = tensor(target)/VALUE_UNIT
        grad = 0.
        for epoch in range(4):
            for idx in torch.randperm(len(obs), device=self.device).split(2048):
                std = self.std()
                ratio = (log_prob(raw[idx], self.actor(obs[idx]), std)-log_old[idx]).exp()
                policy = -torch.minimum(ratio*weight[idx], ratio.clamp(.8, 1.2)*weight[idx]).mean()
                value = F.smooth_l1_loss(self.critic(states[idx]), target[idx])
                loss = policy + .5*value - .001*std.log().sum()
                self.optim.zero_grad(set_to_none=True)
                loss.backward()
                for group in self.optim.param_groups:
                    norm = nn.utils.clip_grad_norm_(group["params"], .5, error_if_nonfinite=True)
                    grad = max(grad, norm.item())
                self.optim.step()
                with torch.no_grad():
                    self.log_std.clamp_(math.log(.04), math.log(.5))
            with torch.no_grad():
                std = self.std()
                change = (old-self.actor(obs)).square()
                kl = ((std/old_sigma).log() + .5*((old_sigma.square()+change)/std.square()-1)).sum(-1).mean().item()
            if kl > .015:
                break
        return dict(kl=kl, epochs=epoch+1, grad=grad, export_error=diff,
                    sigma=self.sigma().tolist(), reward=float(rewards.sum(1).mean()), **batch.stats())
