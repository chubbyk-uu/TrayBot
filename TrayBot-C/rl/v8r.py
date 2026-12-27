"""固定球 SAC 复核。沿用原版均匀回放与 Actor，新增三步 Retrace 和两组温度。"""

import numpy as np
import torch
import v8_sac as sac
from torch.nn import functional as F
from v76pure_sample import inputs

DELTA = 2.0
SCALE = 1 / 8
LAMBDA = 0.9
HORIZON = 3
RAW = sac.WIDTH
# 保存实际采样的高斯动作及其变换后对数密度，避免对饱和动作求 atanh。
WIDTH = RAW + 3


def pack(rows, extra, batch):
    data = sac.pack(rows, extra, batch)
    x = inputs(rows)
    raw, mean = (torch.from_numpy(x[k][..., :2]) for k in ("action", "mean"))
    lp = sac.log_prob(raw, mean, torch.from_numpy(extra[..., 2:4]).log())
    return np.column_stack((data, raw.reshape(-1, 2).numpy(), lp.flatten().numpy()))


class Replay(sac.Replay):
    width = WIDTH

    def sequence(self, idx):
        # 未写满时也只读已写入的行。池尾的新旧拼接、换道和换批由 links 截断。
        slots = (idx[None, :] + torch.arange(HORIZON, device=idx.device)[:, None]) % self.count
        return self.data.index_select(0, slots.flatten()).view(HORIZON, -1, self.width)

    def draw(self, size):
        return self.sequence(torch.randint(self.count, (size,), device=self.data.device))


def links(rows, reward=sac.R):
    tag = rows[..., reward + 4 : reward + 8]
    same = (tag[:-1, :, :3] == tag[1:, :, :3]).all(-1)
    return same & (tag[1:, :, 3] == tag[:-1, :, 3] + 1) & (rows[:-1, :, reward + 1] == 0)


def retrace(one, actual, ratio_log, valid):
    # Q(s0,a0) 的首项是单步目标。后续 TD 残差只用已执行动作，按截断重要性比累乘。
    c = torch.where(valid, LAMBDA * ratio_log.clamp_max(0).exp(), 0.0)
    c1, c2 = c.unbind()
    weight = c1 * c2
    ret = one[0] + sac.GAMMA * c1 * (one[1] - actual[0])
    ret = ret + sac.GAMMA**2 * weight * (one[2] - actual[1])
    return ret, c1.mean(), weight.mean()


def robust(q1, q2, y):
    return (F.huber_loss(q1, y, delta=DELTA) + F.huber_loss(q2, y, delta=DELTA)) * SCALE


class SAC(sac.SAC):
    raw_offset = RAW
    alpha_shape = (2,)
    draws = HORIZON + 1
    stat = sac.STAT + (
        "alpha_quiet",
        "alpha_drive",
        "h_error_quiet",
        "h_error_drive",
        "trace1",
        "trace2",
        "q_clip",
        "actor_clip",
    )

    def temperature(self, g):
        a, b = self.log_alpha.detach().exp().unbind()
        return torch.lerp(a, b, g)

    def entropy_cost(self, g, lp):
        # 对应逐状态熵约束。目标随状态而变，下一状态的目标项不能作为常数丢掉。
        return self.temperature(g) * (lp + sac.entropy_target(g, self.b))

    def dual(self, g, error):
        w = torch.stack((1 - g, g))
        err = (w * error).sum(-1) / w.sum(-1).clamp_min(1.0)
        return -(self.log_alpha * err).sum()

    @torch.no_grad()
    def backup(self, rows, eps):
        action = 2 * self.state_size
        reward = action + 2
        nxt = rows[..., self.state_size : action]
        ng = rows[..., reward + 3]
        na, nlp, mu, ls = self.actor.draw(nxt[..., : self.obs], ng, self.b, eps[:-1])
        # 将新动作与后两拍实际动作合并做一次前向。每条有效连接都有 s'ᵢ = sᵢ₊₁。
        s = torch.cat((nxt, rows[1:, :, : self.state_size]))
        a = torch.cat((na, rows[1:, :, action : reward]))
        q = torch.minimum(*self.target(s, a)).reshape(s.shape[:2])
        one = sac.bootstrap(
            rows[..., reward], rows[..., reward + 1], q[:HORIZON], self.entropy_cost(ng, nlp), 1.0
        )
        lp = sac.log_prob(rows[1:, :, self.raw_offset : self.raw_offset + 2], mu[:-1], ls[:-1])
        return retrace(one, q[HORIZON:], lp - rows[1:, :, -1], links(rows, reward))

    def target_loss(self, rows, eps):
        y, c1, c2 = self.backup(rows, eps)
        return rows[0], y, (c1, c2)

    def loss(self, q1, q2, y):
        return robust(q1, q2, y)

    def diagnostics(self, g, error, aux, qnorm, pnorm):
        stats = []
        for mask in (g < 0.01, g > 0.99):
            stats.append(-(error * mask).sum() / mask.sum().clamp_min(1))
        return (
            *self.log_alpha.detach().exp().unbind(),
            *stats,
            *aux,
            (qnorm > 10).float(),
            (pnorm > 1).float(),
        )
