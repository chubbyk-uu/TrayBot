"""整局采样一组反馈增量，按整局回报训练高斯策略。无逐拍独立假设。"""

import argparse
import csv
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import torch
from v76s_road import BASE
from v761_eval import simulate

SEED = 1120000000
N = 24
DIM = 13


def adapt(w, z):
    # A small low-rank perturbation of the first layer, using the existing
    # common-mode response direction. The final policy has no extra branch.
    v = w.copy()
    a = v[: 256 * 134].reshape(256, 134)
    p = a[:, 0:114:19].sum(1) / 1.45
    for i, (k, g) in enumerate(
        zip((0, 1, 6, 8, 10, 17), (0.045, 0.06, 0.09, 0.055, 0.09, 0.08), strict=True)
    ):
        a[:, k:114:19] *= 1 + g * z[i]
    for i, k, g in [(6, 118, 0.105), (7, 128, 0.018), (8, 129, 0.065), (9, 116, 0.07)]:
        a[:, k] += p * (g * z[i])
    for i, k, g in [(10, 1, 0.4), (11, 2, 0.55), (12, 10, 0.16)]:
        a[:, k] += p * (g * z[i])
        a[:, 19 + k] -= p * (g * z[i])
    return v


def sample(job):
    w, s = job
    m, x = simulate(w, s)
    if m["end"] != "time":
        return -4 + len(x) / 3000, 1
    e = abs(x[:, 6] - x[:, 8])
    start = e[1999:4499].mean()
    before = e[4499:4999].mean()
    impact = e[4999:5799].mean()
    tail = e[5799:6999].mean()
    shake = abs(np.diff(x[3000::20, 14])).mean()
    return -(
        impact
        + 1.2 * before
        + 0.4 * tail
        + 0.25 * start
        + 0.015 * shake
        + 0.7 * max(start - 0.21, 0)
    ), 0


def push_cases(rng, b):
    cases = []
    for i in range(N):
        force = rng.uniform(1.5, 3.8) * rng.choice([-1, 1]) if i % 6 else 0
        cases.append(
            {
                "seed": SEED + N * b + i,
                "ms": 7200,
                "speed": rng.uniform(1.1, 3.0),
                "kind": "flat",
                "height": int(rng.integers(630, 1031)),
                "mode": rng.choice(["fixed_mass", "linear_density"]),
                "challenge": {"push_x_Ns": force} if force else {},
            }
        )
    return cases


def lateral(w, z):
    v = w.copy()
    a = v[: 256 * 134].reshape(256, 134)
    for i, (k, g) in enumerate(
        zip(
            (3, 7, 9, 11, 13, 14, 16, 18),
            (0.22, 0.3, 0.3, 0.45, 0.45, 0.45, 0.3, 0.22),
            strict=True,
        )
    ):
        a[:, k:114:19] *= 1 + g * z[i]
    for i, k, g in [(8, 130, 0.5), (9, 131, 0.5), (10, 132, 0.45), (11, 133, 0.45)]:
        a[:, k] *= 1 + g * z[i]
    left, right = a[:, 4:114:19], a[:, 5:114:19]
    delta = 0.5 * (left - right) * (0.5 * z[12])
    left += delta
    right -= delta
    return v


def edge_cases(rng, b):
    cases = []
    for i in range(N):
        kind = rng.choice(["step", "groove", "pit"], p=[0.45, 0.35, 0.20])
        s = rng.uniform(1.75, 3.0) if i % 5 == 0 else rng.uniform(2.4, 3.0)
        h = rng.uniform(7, 24) if kind == "step" else rng.uniform(16, 48)
        cases.append(
            {
                "seed": 1140000000 + N * b + i,
                "kind": str(kind),
                "speed": s,
                "height": int(rng.integers(630, 1031)),
                "mode": str(rng.choice(["fixed_mass", "linear_density"])),
                "side": str(rng.choice(["left", "right"])),
                "ms": 9400,
                "length": rng.uniform(0.18, 0.39),
                "start": s * rng.uniform(1.6, 2.25),
                "sharp": bool(kind != "pit" and rng.random() < 0.9),
                "mm": h,
                "profile": "follow" if i % 2 else "level",
            }
        )
    return cases


def edge_reward(job):
    w, s = job
    m, x = simulate(w, s)
    tail = x[4000:]
    if not len(tail):
        return -1.0, 1
    loss = (
        0.045 * np.minimum(abs(tail[:, 7]), 3)
        + 0.06 * abs(tail[:, 6] - tail[:, 8])
        + 0.1 * np.minimum(abs(tail[:, 11]), 1.0)
        + 0.15 * abs(tail[:, 12])
    ).mean()
    return -0.3 * (1 - len(x) / 9400) - 0.13 * (m["end"] != "time") - loss, int(
        m["end"] != "time"
    )


def recovery_cases(rng, b):
    cases = push_cases(rng, b)
    for i, s in enumerate(cases):
        s["seed"] = 1160000000 + N * b + i
        if i % 4 == 0:
            s.update(
                speed=rng.uniform(1.1, 2.0),
                kind="uphill",
                grade=rng.uniform(8, 16),
                challenge={},
            )
        elif i % 4 == 1:
            s.update(
                speed=rng.uniform(2.6, 3.0),
                challenge={"push_x_Ns": rng.uniform(-3.0, -1.7)},
            )
        elif i % 4 == 2:
            s.update(
                speed=rng.uniform(1.6, 3.0),
                challenge={"push_x_Ns": rng.uniform(1.7, 3.0)},
            )
        else:
            s.update(speed=rng.uniform(2.8, 3.0), challenge={})
    return cases


def recovery(job):
    w, s = job
    m, x = simulate(w, s)
    if m["end"] != "time":
        return -1.0, 1
    e = abs(x[:, 6] - x[:, 8])
    start = e[1999:4499].mean()
    early = e[4499:4999].mean()
    impact = e[4999:5799].mean()
    tail = e[5799:6999].mean()
    shake = abs(np.diff(x[3000::20, 14])).mean()
    # Preserve acceleration tracking while keeping pressure on the whole grade.
    return -(
        impact + 0.58 * early + 0.70 * tail + 0.25 * max(start - 0.20, 0) + 0.01 * shake
    ), 0


def fit(base, out, steps, edges=False, mixed=False, recipe=None):
    out.mkdir()
    seed = 1140000000 if edges else SEED
    draw, transform, objective = (
        (edge_cases, lateral, edge_reward) if edges else (push_cases, adapt, sample)
    )
    if mixed:
        seed, draw, objective = 1160000000, recovery_cases, recovery
    if recipe is not None:
        seed, draw, transform, objective = recipe
    rng = np.random.default_rng(seed)
    torch.manual_seed(seed)
    mu = torch.nn.Parameter(torch.zeros(DIM))
    opt = torch.optim.Adam([mu], lr=0.047)
    ema = mu.detach().clone()
    w = np.load(base)
    with ThreadPoolExecutor(10) as pool, (out / "episodes.tsv").open("x") as f:
        for b in range(steps):
            t = time.monotonic()
            sigma = float(np.interp(b, [0, steps * 0.75, steps], [0.6, 0.22, 0.10]))
            eps = torch.randn((N, DIM))
            old = torch.distributions.Normal(mu.detach().clone(), sigma)
            z = old.mean + sigma * torch.cat([eps, -eps])
            logp = old.log_prob(z).sum(-1)
            cases = draw(rng, b)
            jobs = [
                (transform(w, q), s) for q, s in zip(z.numpy(), cases * 2, strict=True)
            ]
            rewards, fails = np.array(list(pool.map(objective, jobs))).T
            # Pair baseline is the opposite perturbation on the same road.
            diff = torch.tensor(rewards[:N] - rewards[N:], dtype=torch.float32)
            adv = torch.cat([diff, -diff]).clamp(-0.12, 0.12)
            adv = adv / (adv.std() + 1e-6)
            for _ in range(5):
                now = torch.distributions.Normal(mu, sigma)
                ratio = (now.log_prob(z).sum(-1) - logp).exp()
                loss = -torch.minimum(adv * ratio, adv * ratio.clamp(0.8, 1.2)).mean()
                opt.zero_grad()
                loss.backward()
                opt.step()
                kl = 0.5 * ((mu.detach() - old.mean) / sigma).square().sum()
                if kl > 0.11:
                    break
            ema.lerp_(mu.detach(), 0.18)
            row = {
                "batch": b + 1,
                "sigma": sigma,
                "reward": np.mean(rewards),
                "failures": int(sum(fails)),
                "kl": kl.item(),
                "seconds": time.monotonic() - t,
            }
            row.update({f"z{i}": float(v) for i, v in enumerate(ema)})
            if not b:
                writer = csv.DictWriter(
                    f, fieldnames=row, delimiter="\t", lineterminator="\n"
                )
                writer.writeheader()
            writer.writerow(row)
            if (b + 1) % 20 == 0 or b + 1 == steps:
                f.flush()
                np.save(out / f"z-{b + 1}.npy", ema.numpy())
    np.save(out / "actor.npy", transform(w, ema.numpy()))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--base", type=Path, default=BASE.parent / "actor.npy")
    cli.add_argument("--steps", type=int, default=80)
    group = cli.add_mutually_exclusive_group()
    group.add_argument("--edges", action="store_true")
    group.add_argument("--mixed", action="store_true")
    args = cli.parse_args()
    fit(args.base, args.out, args.steps, args.edges, args.mixed)
