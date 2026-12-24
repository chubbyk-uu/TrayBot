"""V7.6-1a 固定球平地训练。"""

import argparse
import csv
import json
import time
from pathlib import Path

import numpy as np
import torch
import v76_native as native
from cuda_batch import CudaBackward
from torch import nn
from v7 import ROOT, gae, init, logprob, mlp
from v76 import Actor, reward

S = native.state
D = S - 16
M = 2 * S + 4
SEED = 770000000
TOTAL = 6500


def score(b):
    m = torch.from_numpy(b[..., M:])
    r = reward(
        speed_error=m[..., 2],
        yaw_error=m[..., 3],
        path_error=m[..., 4],
        lean=m[..., 5],
        drift=m[..., 6],
        parked=m[..., 7],
        saturation=m[..., 8],
        slew=m[..., 9],
        dt=m[..., 0],
        failure=m[..., 1] > 1,
    )
    # Positive capture incentive: do not learn to avoid the parked latch to escape drift cost.
    return (r + 0.35 * m[..., 7] * m[..., 0] / 0.02).numpy()


class PPO:
    def __init__(self, extra=0):
        self.actor = Actor().cuda()
        nn.init.orthogonal_(self.actor.net[-1].weight, 0.01)
        nn.init.zeros_(self.actor.net[-1].bias)
        self.critic = mlp([S + extra, 512, 256, 128, 1]).cuda()
        self.params = [*self.actor.parameters(), *self.critic.parameters()]
        self.opt = torch.optim.Adam(
            [
                {"params": self.actor.parameters(), "lr": 3e-4},
                {"params": self.critic.parameters(), "lr": 1e-3},
            ],
            eps=1e-5,
            fused=True,
        )
        self.graph = None

    def penalty(self, x, mu):
        return 0.0

    def noise_scale(self, x):
        return 1.0

    def action(self, x):
        return self.actor(x[:, :D])

    def backward(self, x, raw, old, adv, target):
        self.opt.zero_grad(set_to_none=True)
        mu = self.action(x)
        logp = logprob(mu, raw, self.actor.log_std.exp() * self.noise_scale(x))
        ratio = (logp - old).exp()
        cost = -torch.minimum(adv * ratio, adv * ratio.clamp(0.8, 1.2)).mean()
        value = (self.critic(x).flatten() - target).square().mean()
        (
            cost + self.penalty(x, mu) - 0.0005 * self.actor.log_std.sum() + value
        ).backward()
        g = nn.utils.clip_grad_norm_(self.actor.parameters(), 1.0)
        cg = nn.utils.clip_grad_norm_(self.critic.parameters(), 1.0)
        return torch.stack([cost.detach(), value.detach(), g, cg])

    def inputs(self, b, i):
        r = score(b)
        a = torch.from_numpy(b.reshape(-1, b.shape[-1])).cuda()
        x, nxt = a[:, :S], a[:, S : 2 * S]
        mu, raw = a[:, 2 * S : M].chunk(2, -1)
        lr = np.interp(i, [1, 5000, TOTAL], [3e-4, 1.35e-4, 2.5e-5])
        return r, x, nxt, mu, raw, lr

    def update(self, b, i):
        r, x, nxt, mu, raw, lr = self.inputs(b, i)
        self.opt.param_groups[0]["lr"] = float(lr)
        with torch.no_grad():
            scale = self.noise_scale(x)
            std = self.actor.log_std.exp() * scale
            old = logprob(mu, raw, std)
            v, nv = (
                self.critic(torch.cat((x, nxt))).reshape(2, *r.shape).cpu().numpy()
                * 100
            )
            end = b[..., M + 1]
            adv, ret = gae(r, end, v, nv, lam=0.97)
            advantage = torch.from_numpy(
                ((adv - adv.mean()) / (adv.std() + 1e-6)).flatten()
            ).cuda()
            target = torch.from_numpy(ret.flatten() / 100).cuda()
            mc = r.copy()
            back = nv[:, -1]
            for k in reversed(range(r.shape[1])):
                back = r[:, k] + 0.99 * np.where(
                    end[:, k] == 0, back, np.where(end[:, k] == 1, nv[:, k], 0.0)
                )
                mc[:, k] = back
            ev = 1 - (mc - v).var() / max(mc.var(), 1e-6)
        if not self.actor.log_std.requires_grad:
            return self.warmup(x, target, mc, v, ev, r)
        logs = []
        for epoch in range(4):
            for idx in torch.randperm(len(x), device="cuda").chunk(4):
                args = tuple(q[idx] for q in (x, raw, old, advantage, target))
                if self.graph is None:
                    self.graph = CudaBackward(self.backward, self.params, args)
                logs.append(self.graph.replay(args).clone())
                self.opt.step()
                with torch.no_grad():
                    self.actor.log_std.clamp_(
                        min=self.actor.floor, max=torch.zeros_like(self.actor.log_std)
                    )
            with torch.no_grad():
                s = self.actor.log_std.exp() * scale
                shift = (mu - self.action(x)).square()
                kl = (
                    ((s / std).log() + 0.5 * (shift + std.square()) / s.square() - 0.5)
                    .sum(-1)
                    .mean()
                    .item()
                )
            if kl > 0.020:
                break
        cost, value, g, cg = torch.stack(logs).mean(0).tolist()
        if not np.isfinite([cost, value, g, cg, ev, kl]).all():
            raise FloatingPointError(i)
        return {
            "lr": lr,
            "kl": kl,
            "epochs": epoch + 1,
            "policy": cost,
            "value": value,
            "grad": g,
            "critic_grad": cg,
            "ev": ev,
            "reward": r.mean(),
            "common": self.actor.log_std[0].exp().item(),
            "diff": self.actor.log_std[1].exp().item(),
        }


def pilot(w):
    probes = []
    for mode in ("still", "pitch", "forward", "left", "right"):
        s = {
            "kind": "flat",
            "speed": 0.3,
            "plane": True,
            "stand": mode in ("still", "pitch"),
            "yaw": {"left": 0.3, "right": -0.3}.get(mode, 0.0),
            "seed": 760000100,
        }
        z = np.zeros((500, 6), "f")
        if mode == "pitch":
            z[50:68, 4] = np.deg2rad(2) * np.sin(np.arange(18) * np.pi / 18) ** 2
        x, end = native.probe(
            str(ROOT), json.dumps(s), w, np.zeros(0, "f"), z, True, True
        )
        probes.append(
            {
                "task": mode,
                "end": end,
                "seconds": len(x) / 1000,
                "lean": np.rad2deg(x[:, 28].max()),
                "net_mm": abs(0.001 * x[:, 21].sum()) * 1000,
                "v": x[4500:5800, 21].mean() if len(x) >= 5800 else None,
                "yaw": x[7000:8500, 22].mean() if len(x) >= 8500 else None,
            }
        )
    return probes


def run(out, steps, pause):
    out.mkdir()
    init(SEED)
    rng = np.random.default_rng(SEED)
    net = PPO()
    pool = native.ChassisPool(str(ROOT), SEED)
    ema = net.actor.export().copy()
    with (out / "updates.tsv").open("x") as f:
        for i in range(1, steps + 1):
            start = time.monotonic()
            std = net.actor.log_std.detach().exp().cpu().numpy()
            b = pool.rollout(
                i,
                net.actor.export(),
                rng.standard_normal((48, 128, 2), dtype="f") * std,
            )
            sampled = time.monotonic()
            log = net.update(b, i)
            raw = net.actor.export()
            ema += (raw - ema) / 64
            m = b[..., M:]
            finished = m[..., 1] > 0
            if i == 1:
                x = torch.from_numpy(b[..., :D].reshape(-1, D)).cuda()
                assert x.shape == (6144, 134)
                where = np.argwhere(m[..., 1] > 1)
                if len(where):
                    j, k = where[0]
                    np.savez_compressed(
                        out / "first-failure.npz", row=b[j, : k + 1], lane=j
                    )
            row = dict(
                batch=i,
                sample_s=sampled - start,
                update_s=time.monotonic() - sampled,
                episodes=finished.sum(),
                falls=(m[..., 1] > 1).sum(),
                age=m[..., 10].mean(),
                v_err=m[..., 2].mean(),
                w_err=m[..., 3].mean(),
                parked=m[..., 7].mean(),
                saturation=m[..., 8].mean(),
                **log,
            )
            if i == 1:
                writer = csv.DictWriter(
                    f, fieldnames=row, delimiter="\t", lineterminator="\n"
                )
                writer.writeheader()
            writer.writerow(row)
            if i % 25 == 0 or i == steps:
                f.flush()
            if i in (1, 50, 100, 200, 1250) or i % 500 == 0 or i == steps:
                w = raw if i <= 200 else ema
                np.save(out / f"actor-{i}.npy", w)
                (out / f"probe-{i}.json").write_text(json.dumps(pilot(w), indent=2))
                print(i, row, flush=True)
            if pause and i == 200 and steps > 200:
                deadline = time.monotonic() + 1800
                while not (out / "continue").exists():
                    if (out / "stop").exists() or time.monotonic() > deadline:
                        return
                    time.sleep(1)
    np.save(out / "raw.npy", raw)
    np.save(out / "ema.npy", ema)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--steps", type=int, default=200)
    cli.add_argument("--pause", action="store_true")
    args = cli.parse_args()
    if not 1 <= args.steps <= TOTAL:
        cli.error("steps must be between 1 and 6500")
    run(args.out, args.steps, args.pause)
