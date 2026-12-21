"""V3-C 左右对称残差策略和训练专用价值网络。"""
import math

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from batch_c import CHANNELS, HIDDEN, INPUTS, PRIV, native
from ppo import advantages, export
from cuda_batch import CudaBackward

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
        self.register_buffer("swap", torch.tensor([1, 0, 2, 3]), persistent=False)
        self.register_buffer("directions", torch.tensor([1., 1., 1., -1.]))

    def reflect(self, x):
        return x.index_select(-1, self.order) * self.signs

    def forward(self, x):
        y, z = self.net(x), self.net(self.reflect(x))
        if self.critic:
            return .5 * (y + z).squeeze(-1)
        return .5 * (y + z[..., self.swap] * self.directions)


def reward(batch, caps):
    """All terms use actual elapsed seconds. Short episodes never use the acceptance clock."""
    speed, excess, yaw, ball2, outside, lean2, vel2, peak, dt, gain, _ = batch.cost.transpose(2, 0, 1)
    tracking = 6*speed + 18*excess + 3*yaw
    balance = ball2/.025**2 + 3*outside/.05**2 + .25*lean2/.25**2 + .12*vel2/.5**2
    # The first seven features are interval integrals. Restore their mean rates
    # before combining with instantaneous effort, even for a partial final step.
    state_rate = (tracking + balance) / np.maximum(dt, 1e-6)
    caps = np.asarray(caps, np.float32)
    normalized = np.divide(batch.delta, caps, out=np.zeros_like(batch.delta), where=caps > 0)
    motion = np.diff(normalized, axis=1, prepend=np.zeros_like(normalized[:, :1]))
    effort = (.05 + 1.5*(1.-gain)) * np.square(normalized).sum(-1) + .05*np.square(motion).sum(-1)
    # Bounded, positive running reward. The only cumulative distance penalty
    # is a peak increment; even losing the ball cannot save the failure charge.
    r = 6*dt / (1 + (state_rate + effort)/6) - 20*peak
    last = batch.mask.sum(1)-1
    complete = np.array([m["road"]["covered"] or m["road"]["kind"] == "flat" for m in batch.metrics])
    r[np.arange(len(last)), last] += np.where(batch.failed, -50., 2.+3.*complete)
    return np.where(batch.mask, r, 0.).astype(np.float32)


def log_prob(x, mu, std):
    # The tanh and the state-dependent actuator scale are identical when
    # evaluating old and new densities on the same latent sample.
    return (-.5*((x-mu)/std).square()-std.log()).sum(-1)


class Agent:
    actor_lr, critic_lr, initial_std, minibatch = 3e-4, 1e-3, .20, 512

    def __init__(self, device, *, cuda_graph=True):
        self.device = device
        self.cuda_graph = cuda_graph and torch.device(device).type == "cuda"
        self.graph = None
        self.std_order = torch.tensor([0, 0, 1, 2], device=device)
        self.actor = SymmetricMLP().to(device)
        self.critic = SymmetricMLP(critic=True).to(device)
        self.log_std = nn.Parameter(torch.full((3,), math.log(self.initial_std), device=device))
        self.optim = torch.optim.Adam([
            dict(params=[*self.actor.parameters(), self.log_std], lr=self.actor_lr),
            dict(params=self.critic.parameters(), lr=self.critic_lr)], eps=1e-5)

    def std(self):
        return self.log_std.exp()[self.std_order]

    def sigma(self):
        return self.std().detach().cpu().numpy()

    def _backward(self, obs, states, raw, log_old, weight, target, active):
        self.optim.zero_grad(set_to_none=True)
        std = self.std().index_select(-1, active)
        mu = self.actor(obs).index_select(-1, active)
        ratio = (log_prob(raw, mu, std)-log_old).exp()
        policy = -torch.minimum(ratio*weight, ratio.clamp(.8, 1.2)*weight).mean()
        value = F.smooth_l1_loss(self.critic(states), target)
        loss = policy + .5*value - .001*std.log().sum()
        loss.backward()
        # Check both original norms together on the host before stepping Adam.
        norms = [nn.utils.clip_grad_norm_(group["params"], .5) for group in self.optim.param_groups]
        return torch.stack(norms).max()

    def _minibatch(self, inputs):
        if self.cuda_graph and len(inputs[0]) == self.minibatch:
            # The enabled channels and the last minibatch size can change.
            if self.graph is None or self.graph.inputs[-1].shape != inputs[-1].shape:
                params = [p for g in self.optim.param_groups for p in g["params"]]
                self.graph = CudaBackward(self._backward, params, inputs)
            norm = self.graph.replay(inputs)
        else:
            norm = self._backward(*inputs)
        grad = norm.item()
        if not math.isfinite(grad):
            raise RuntimeError("non-finite PPO gradient")
        self.optim.step()
        with torch.no_grad():
            self.log_std.clamp_(math.log(.04), math.log(.5))
        return grad

    def update(self, batch, caps):
        mask = batch.mask
        enabled = np.asarray(caps) > 0
        if not enabled.any():
            raise ValueError("at least one active action is required")
        active = torch.as_tensor(np.flatnonzero(enabled), device=self.device)

        def select(x):
            return x.index_select(-1, active)

        def tensor(x):
            return torch.from_numpy(x[mask]).to(self.device)
        obs, priv, old, raw = map(tensor, (batch.obs, batch.priv, batch.mean, batch.raw))
        states = torch.cat((obs, priv), -1)
        rewards = reward(batch, caps)
        with torch.no_grad():
            diff = (self.actor(obs)-old).abs().max().item()
            if not diff < 2e-5:
                raise RuntimeError(f"native actor disagreement {diff}")
            old, raw = select(old), select(raw)
            old_sigma = select(self.std())
            log_old = log_prob(raw, old, old_sigma)
            values = np.zeros_like(rewards)
            values[mask] = self.critic(states).cpu().numpy() * VALUE_UNIT
        factor = 100/batch.hz
        adv, target = advantages(rewards, values, mask, gamma=.995**factor, lam=.96**factor)
        weight = tensor(adv)
        weight = (weight-weight.mean())/weight.std().clamp_min(1e-6)
        # Pre-update predictions vs the current rollout's lambda returns.
        y = target[mask]
        variance = float(y.var())
        explained = 1.-float((y-values[mask]).var())/variance if variance > 1e-12 else 0.
        target = tensor(target)/VALUE_UNIT
        grad = 0.
        updates = 0
        for epoch in range(4):
            for idx in torch.randperm(len(obs), device=self.device).split(self.minibatch):
                inputs = (obs[idx], states[idx], raw[idx], log_old[idx], weight[idx], target[idx], active)
                grad = max(grad, self._minibatch(inputs))
                updates += 1
            with torch.no_grad():
                std = select(self.std())
                change = (old-select(self.actor(obs))).square()
                kl = ((std/old_sigma).log() + .5*((old_sigma.square()+change)/std.square()-1)).sum(-1).mean().item()
            if kl > .015:
                break
        with torch.no_grad():
            value_loss = F.smooth_l1_loss(self.critic(states), target).item()
        return dict(kl=kl, epochs=epoch+1, grad=grad, export_error=diff, optimizer_steps=updates,
                    value_loss=value_loss, explained_variance=explained,
                    sigma=self.sigma()[enabled].tolist(), reward=float(rewards.sum(1).mean()),
                    **batch.stats(enabled))
