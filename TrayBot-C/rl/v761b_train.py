"""V7.6-1b 单种子，先预热 Critic，后更新底盘。"""

import argparse
import copy
import csv
import json
import time
from pathlib import Path

import numpy as np
import torch
from e6 import write
from torch import nn
from v7 import init
from v76 import RoadTransition
from v761_train import PPO, D, M, S
from v761b_course import (
    BANK,
    BASE,
    BUDGET,
    EXTRA,
    SEED,
    course,
    pool,
    road_score,
    states,
)

SCHEDULE = RoadTransition(3.0e-4)


class ReturnRange(nn.Module):
    def __init__(self, upper=283):
        super().__init__()
        self.span = (upper + 11) / 100

    def forward(self, x):
        # The 1b critic was capped at 2.83 per step, -11 occurs only on termination.
        # The critic uses units of 100. Bound extrapolation on unseen contact states.
        return self.span * torch.sigmoid(x) - 0.11


class RoadPPO(PPO):
    base = BASE
    score = staticmethod(road_score)
    draw = staticmethod(course)
    seed = SEED
    probe_seed = 810000000
    warm_seed = 830000000
    upper = 283
    std = (0.045, 0.065)
    rates = (SCHEDULE.flat_start_lr / 3, 6e-5, 1.5e-5)

    def __init__(self):
        super().__init__(EXTRA)
        self.critic.append(ReturnRange(self.upper))
        self.actor.net.load_state_dict(load_model(self.base).state_dict())
        self.reference = copy.deepcopy(self.actor).requires_grad_(False)
        with torch.no_grad():
            self.actor.log_std.copy_(torch.tensor(self.std).log())
        self.opt.param_groups[1]["lr"] = 1.0e-3

    def sampler_weights(self):
        return self.actor.export()

    def inputs(self, b, i):
        active = SCHEDULE.prepare(i - 1, self.actor, self.opt)
        self.opt.param_groups[1]["lr"] = 6.0e-4 if active else 1.0e-3
        lr = np.interp(i, [51, 1500, BUDGET], self.rates) if active else 0.0
        a = torch.from_numpy(b.reshape(-1, b.shape[-1]))
        x, nxt = [torch.from_numpy(z).cuda() for z in states(a.numpy())]
        mu, raw = a[:, 2 * S : M].cuda().chunk(2, -1)
        return self.score(b), x, nxt, mu, raw, lr

    def penalty(self, x, mu):
        # Only the twelve rotating flat lanes. No teacher or privileged Actor input.
        flat = (x[:, S - 1] < 3.5).float()
        change = 12 * (
            torch.tanh(mu * 0.5) - torch.tanh(0.5 * self.reference(x[:, :D]))
        )
        return 0.35 * (flat * change.square().sum(-1)).mean()

    def warmup(self, x, target, mc, v, ev, r):
        loss = []
        for _ in range(4):
            for idx in torch.randperm(len(x), device="cuda").chunk(4):
                self.opt.zero_grad(set_to_none=True)
                z = (self.critic(x[idx]).flatten() - target[idx]).square().mean()
                z.backward()
                g = nn.utils.clip_grad_norm_(self.critic.parameters(), 1.0)
                self.opt.step()
                loss.append(torch.stack([z.detach(), g]))
        value, cg = torch.stack(loss).mean(0).tolist()
        return {
            "lr": 0.0,
            "kl": 0.0,
            "epochs": 4,
            "policy": 0.0,
            "value": value,
            "grad": 0.0,
            "critic_grad": cg,
            "ev": ev,
            "reward": r.mean(),
            "common": self.std[0],
            "diff": self.std[1],
        }


def load_model(path=BASE):
    from v76 import Actor

    net = Actor().net
    nn.utils.vector_to_parameters(torch.from_numpy(np.load(path)), net.parameters())
    return net


@torch.no_grad()
def validate(net, samples, step):
    rows = []
    stats = {}
    for plan, b in samples:
        r = net.score(b)
        x, nxt = states(b.reshape(-1, b.shape[-1]))
        v, nv = [
            net.critic(torch.from_numpy(a).cuda()).reshape(r.shape).cpu().numpy() * 100
            for a in (x, nxt)
        ]
        end = b[..., M + 1]
        ret = r.copy()
        tail = nv[:, -1]
        for k in reversed(range(r.shape[1])):
            tail = r[:, k] + 0.99 * np.where(
                end[:, k] == 0, tail, np.where(end[:, k] == 1, nv[:, k], 0.0)
            )
            ret[:, k] = tail
        for j, s in enumerate(plan):
            name = s.get("kind", "protect")
            ch = s.get("challenge", {})
            if "push_x_Ns" in ch or "push_y_Ns" in ch:
                name = "push"
            if "wheel_mu" in ch and ch["wheel_mu"] < 0.25:
                name = "low_mu"
            stats.setdefault(name, []).append([v[j], ret[j]])
            stats.setdefault("all", []).append([v[j], ret[j]])
            for t in np.flatnonzero(end[j] > 1):
                last = np.flatnonzero(end[j, :t])
                a = slice(max(last[-1] + 1 if len(last) else 0, t - 24), t + 1)
                stats.setdefault("last_500ms", []).append([v[j, a], ret[j, a]])
                tail = slice(max(a.start, t - 4), t + 1)
                stats.setdefault("last_100ms", []).append([v[j, tail], ret[j, tail]])
    for name, pairs in stats.items():
        v, y = np.concatenate(pairs, axis=1)
        rows.append(
            {
                "batch": step,
                "group": name,
                "samples": len(v),
                "n": len(pairs),
                "ev": 1 - np.var(v - y) / max(np.var(y), 1e-6),
                "bias": (v - y).mean(),
                "mae": abs(v - y).mean(),
                "mean_return": y.mean(),
            }
        )
    return rows


def refit(net, cache):
    # Critic-only replay of the same 50 on-policy batches. Stitch by lane
    # within a bank, never across resets or replacement of a road model.
    inputs = []
    targets = []
    weights = []
    for i in range(0, 50, 10):
        b = np.concatenate(cache[i : i + 10], axis=1)
        r = net.score(b)
        x, nxt = states(b.reshape(-1, b.shape[-1]))
        with torch.no_grad():
            nv = (
                net.critic(torch.from_numpy(nxt).cuda()).reshape(r.shape).cpu().numpy()
                * 100
            )
        end = b[..., M + 1]
        ret = r.copy()
        back = nv[:, -1]
        age = np.full(len(b), 1000)
        weight = np.ones_like(ret)
        for k in reversed(range(r.shape[1])):
            back = r[:, k] + 0.99 * np.where(
                end[:, k] == 0, back, np.where(end[:, k] == 1, nv[:, k], 0.0)
            )
            ret[:, k] = back
            age = np.where(end[:, k] > 1, 0, np.where(end[:, k] == 1, 1000, age + 1))
            weight[:, k] += 5 * (age < 25)
        inputs.append(x)
        targets.append(ret.ravel() / 100)
        weights.append(weight.ravel())
    data, y, w = [
        torch.from_numpy(np.concatenate(z)).cuda() for z in (inputs, targets, weights)
    ]
    net.opt.param_groups[1]["lr"] = 3e-4
    for _ in range(10):
        for j in torch.randperm(len(y), device="cuda").split(2048):
            net.opt.zero_grad(set_to_none=True)
            loss = ((net.critic(data[j]).flatten() - y[j]).square() * w[j]).mean()
            loss.backward()
            nn.utils.clip_grad_norm_(net.critic.parameters(), 1.0)
            net.opt.step()
    cache.clear()


def fixtures(net):
    samples = []
    rng = np.random.default_rng(net.probe_seed)
    for bank in [3, 12, 20]:
        plan = net.draw(bank, net.probe_seed)
        std = net.actor.log_std.detach().exp().cpu().numpy()
        b = pool(plan).rollout(
            6500, net.sampler_weights(), rng.standard_normal((48, 800, 2), dtype="f") * std
        )
        samples.append((plan, b))
    return samples


def run(out, steps, pause, trainer=RoadPPO):
    out.mkdir()
    init(trainer.seed)
    net = trainer()
    rng = np.random.default_rng(trainer.seed)
    ema = net.actor.export().copy()
    base = np.load(net.base)
    np.testing.assert_array_equal(ema, base)
    sigma = net.actor.log_std.detach().cpu().clone()
    validation = fixtures(net)
    report = validate(net, validation, 0)
    cache = []
    with (
        (out / "updates.tsv").open("x") as f,
        (out / "course.jsonl").open("x") as manifest,
    ):
        for i in range(1, steps + 1):
            start = time.monotonic()
            if (i - 1) % (10 if i <= 50 else BANK) == 0:
                # The first 50 batches use five independent road draws. No dev cases.
                plan = (
                    net.draw((i - 1) // 10, net.warm_seed)
                    if i <= 50
                    else net.draw((i - 1) // BANK, net.seed)
                )
                print(json.dumps(plan), file=manifest, flush=True)
                sampler = pool(plan)
            std = net.actor.log_std.detach().exp().cpu().numpy()
            b = sampler.rollout(
                6500,
                net.sampler_weights(),
                rng.standard_normal((48, 128, 2), dtype="f") * std,
            )
            sampled = time.monotonic()
            log = net.update(b, i)
            if i <= 50:
                cache.append(b)
            if i == 50:
                before = validate(net, validation, 50)
                write(out / "before-refit.tsv", before)
                refit(net, cache)
            raw = net.actor.export()
            if i <= 50:
                np.testing.assert_array_equal(raw, base)
                assert torch.equal(net.actor.log_std.detach().cpu(), sigma)
            ema += (raw - ema) / 64
            m = b[..., M:]
            falls = m[..., 1] > 1
            fwd = m[..., 11] == 4
            assert fwd.sum() == 36 * 128
            if not np.isfinite(list(log.values())).all():
                raise FloatingPointError(i)
            if falls.any() and not (out / "failure.npz").exists():
                j, k = np.argwhere(falls)[0]
                np.savez_compressed(
                    out / "failure.npz", lane=j, batch=i, row=b[j, : k + 1]
                )
            push = (abs(b[..., D + 12 : D + 14]).max(-1) > 0) & fwd
            since = -b[..., D + 14]
            recovering = push & (since >= 0) & (since < 0.8)
            unload = (b[..., D + 6 : D + 8].min(-1) <= 0) & fwd & (m[..., 10] > 100)
            row = dict(
                batch=i,
                sample_s=sampled - start,
                update_s=time.monotonic() - sampled,
                episodes=(m[..., 1] > 0).sum(),
                falls=falls.sum(),
                flat_falls=falls[36:].sum(),
                speed=m[..., 2].mean(),
                yaw=m[..., 3].mean(),
                flat=(~fwd).sum(),
                push_ticks=(push & (since >= 0) & (since < 0.05)).sum(),
                recover_ticks=recovering.sum(),
                unload_ticks=unload.sum(),
                recover_error=m[..., 2][recovering].sum(),
                **log,
            )
            if i == 1:
                writer = csv.DictWriter(
                    f, fieldnames=row, delimiter="\t", lineterminator="\n"
                )
                writer.writeheader()
            writer.writerow(row)
            if i == 50 or i % 500 == 0 or i == steps:
                f.flush()
                np.save(out / f"actor-{i}.npy", ema)
                report.extend(validate(net, validation, i))
                write(out / f"value-{i}.tsv", report)
                print(row, flush=True)
            if pause and i == 50:
                deadline = time.monotonic() + 1800
                while not (out / "continue").exists():
                    if (out / "stop").exists() or time.monotonic() > deadline:
                        return
                    time.sleep(1)
    np.save(out / "ema.npy", ema)
    np.save(out / "raw.npy", raw)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--steps", type=int, default=BUDGET)
    cli.add_argument("--pause", action="store_true")
    args = cli.parse_args()
    if not 50 <= args.steps <= BUDGET:
        cli.error("50..2000 batches")
    run(args.out, args.steps, args.pause)
