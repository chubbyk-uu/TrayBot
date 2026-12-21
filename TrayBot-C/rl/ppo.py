"""有限时长任务的残差 PPO。仿真按整局采样，不把下一次复位当作末帧的后继。"""
import json
import numpy as np
import torch
from scipy.signal import lfilter
from torch import nn

from batch import ROOT, native

GAMMA = .995


def network(output):
    net = nn.Sequential(nn.Linear(native.inputs, native.hidden), nn.Tanh(),
                        nn.Linear(native.hidden, native.latent), nn.Tanh(),
                        nn.Linear(native.latent, output))
    nn.init.zeros_(net[-1].weight)
    nn.init.zeros_(net[-1].bias)
    return net


class MirrorActor(nn.Module):
    """用同一网络计算原观测和镜像观测，把镜像动作换回车身坐标再取均值。"""
    def __init__(self):
        super().__init__()
        self.net = network(4)
        order = torch.arange(native.inputs).reshape(-1, native.width)
        order[:, [7, 8, 26, 27]] = order[:, [8, 7, 27, 26]]
        signs = torch.ones_like(order, dtype=torch.float32)
        signs[:, native.odd] = -1.
        self.register_buffer("order", order.flatten())
        self.register_buffer("signs", signs.flatten())
        self.register_buffer("directions", torch.tensor([1., 1., 1., -1.]))

    def reflect(self, obs):
        return obs.index_select(-1, self.order) * self.signs

    def forward(self, obs):
        direct = self.net(obs)
        flipped = self.net(self.reflect(obs))
        return .5 * (direct + flipped[..., [1, 0, 2, 3]] * self.directions)

    @torch.no_grad()
    def feedback(self, *, velocity, speed=0., pitch_rate=0., steer=0., position=0.):
        """把已有的滚动补偿写成两层有界反馈，PPO 只调整输出层的无偏置权重。"""
        cfg = json.loads((ROOT / "traybot.json").read_text())
        arm = 5. / 7 * .001 * cfg["tray"]["pitch_to_surface_mm"] + cfg["ball_radius"]
        for p in self.net.parameters():
            p.zero_()
            p.requires_grad_(False)
        first, middle, final = self.net[0], self.net[2], self.net[4]
        # Undo the relative gyro / velocity scales in observe(). The signs
        # follow the rolling correction in Classical::feedback.
        x = first.weight[:, -native.width:]
        for i, j in enumerate((21, 22, 5, 1, 6, 19, 20)):
            x[i, j] = 1.
        x[0, 31] = arm * 3. / .4
        x[1, 30] = -arm * 3. / .4
        middle.weight.fill_diagonal_(1.)
        y = final.weight
        y[2, 0], y[3, 1] = -velocity, velocity
        y[:2, 2], y[:2, 3] = -speed, pitch_rate
        y[0, 4], y[1, 4] = -steer, steer
        y[2, 5], y[3, 6] = -position, position
        y.requires_grad_(True)


def export(actor):
    return nn.utils.parameters_to_vector(actor.parameters()).detach().cpu().numpy()


def reward(batch):
    # Per-decision integrals in SI, weighted by physical scales. The peak
    # increments telescope to the episode's largest distance from center.
    ball, velocity, tilt, speed, yaw, torque, slew, peak = batch.cost.transpose(2, 0, 1)
    cost = (ball / .03**2 + .12 * velocity / .5**2 + .1 * tilt / .25**2
            + .35 * speed / .20**2 + .25 * yaw / .40**2
            + .002 * torque + .001 * slew / 1000**2)
    changes = np.diff(batch.delta, axis=1, prepend=np.zeros_like(batch.delta[:, :1]))
    cost += .005 * (.2 * np.square(batch.delta).sum(-1) + np.square(changes).sum(-1))
    r = np.where(batch.mask, .002 - cost - .5 * peak / .1, 0.)
    r[np.arange(len(r)), batch.mask.sum(1) - 1] -= 8 * batch.failed
    return r


def relative_reward(rewards, reference, mask, gamma=GAMMA):
    # The reference is independent of the sampled actions. Charge its entire
    # remaining discounted return on the final step if this episode ends first.
    diff = np.where(mask, rewards - reference, 0.)
    last = mask.sum(1) - 1
    tail = np.where(mask, 0., reference)
    weights = gamma ** np.maximum(0, np.arange(mask.shape[1]) - last[:, None])
    diff[np.arange(len(last)), last] -= (tail * weights).sum(1)
    return diff


def advantages(rewards, values, mask, gamma=GAMMA, lam=.96):
    # Both physical failure and the 16 s task boundary end this return.
    v = np.where(mask, values, 0.)
    td = np.where(mask, rewards - v, 0.)
    td[:, :-1] += gamma * v[:, 1:]
    adv = lfilter([1.], [1., -gamma * lam], td[:, ::-1], axis=1)[:, ::-1].astype(np.float32)
    return adv, adv + v


def logprob(actions, means, sigma):
    # Fixed sigma and the same tanh transform on both sides: constants and
    # Jacobian cancel in the PPO ratio. Evaluate at the sampled latent action.
    return -.5 * ((actions - means) / sigma).square().sum(-1)


class PPO:
    def __init__(self, device, mirror=False, feedback=False, speed_gain=0.):
        self.device = device
        self.actor = (MirrorActor() if mirror or feedback or speed_gain else network(4)).to(device)
        if feedback or speed_gain:
            self.actor.feedback(velocity=float(feedback), speed=speed_gain)
        self.critic = network(1).to(device)
        self.optim = torch.optim.Adam([
            dict(params=self.actor.parameters(), lr=1e-4),
            dict(params=self.critic.parameters(), lr=5e-4)], eps=1e-5)

    def update(self, batch, sigma, reference=None):
        mask = batch.mask
        obs = torch.from_numpy(batch.obs[mask]).to(self.device)
        raw = torch.from_numpy(batch.raw[mask]).to(self.device)
        old = torch.from_numpy(batch.mean[mask]).to(self.device)
        old_logp = logprob(raw, old, sigma)
        rewards = reward(batch)
        if reference is not None:
            rewards = relative_reward(rewards, reference, mask)
        values = np.zeros_like(rewards)
        with torch.no_grad():
            difference = (self.actor(obs) - old).abs().max().item()
            if not difference < 2e-5:
                raise RuntimeError(f"native/PyTorch actor disagreement {difference}")
            values[mask] = self.critic(obs).squeeze(-1).cpu().numpy()
        adv, returns = advantages(rewards, values, mask)
        adv = torch.from_numpy(adv[mask]).to(self.device)
        weight = (adv - adv.mean()) / adv.std().clamp_min(1e-6)
        target = torch.from_numpy(returns[mask]).to(self.device)
        for epoch in range(4):
            for idx in torch.randperm(len(obs), device=self.device).split(2048):
                ratio = (logprob(raw[idx], self.actor(obs[idx]), sigma) - old_logp[idx]).exp()
                loss = -torch.minimum(ratio * weight[idx], ratio.clamp(.8, 1.2) * weight[idx]).mean()
                value = self.critic(obs[idx]).squeeze(-1)
                loss = loss + .5 * (value - target[idx]).square().mean()
                self.optim.zero_grad(set_to_none=True)
                loss.backward()
                for group in self.optim.param_groups:
                    nn.utils.clip_grad_norm_(group["params"], .5, error_if_nonfinite=True)
                self.optim.step()
            with torch.no_grad():
                kl = .5 * ((self.actor(obs) - old) / sigma).square().sum(-1).mean().item()
            if kl > .015:
                break
        return dict(kl=kl, epochs=epoch + 1, export_error=difference,
                    reward=float(rewards.sum(1).mean()), steps=int(mask.sum()),
                    residual_rms=float(np.sqrt(np.mean(batch.delta[mask]**2))))
