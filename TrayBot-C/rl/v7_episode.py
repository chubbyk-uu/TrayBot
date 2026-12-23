"""整局参数探索。一次抽取的策略分支系数只计一次似然。"""

from pathlib import Path
import sys
import time
import numpy as np
import torch
from torch import nn
from e6 import write
from v7 import ROOT, native, GAINS, init, N, S
from v7_train import reward_drive

SCALE = torch.tensor(
    [0.04, 0.32, 0.22, 0.42, 0.25, 0.75, 0.08, 0.2, 0.16, 0.24, 0.26, 0.05, 0.05, 0.08, 0.3, 0.25]
)


def train(z, source, seed, count, transitions=False):
    z.mkdir()
    init(seed)
    start = time.monotonic()
    p = native.Pool(str(ROOT), N, seed, False, True, True, GAINS)
    p.driving(str(ROOT))
    w = np.load(source)
    scale = SCALE
    change = w.size == 74645
    refine = w.size == 74653
    if transitions:
        import json
        from v7_terrain import terrain
        from e6 import normalize
        from v5 import manifest

        assert refine
        change = refine = False
        banks = [p]
        plans = []
        for i in range(6):
            current = seed + 100000 * i
            if i:
                b = native.Pool(str(ROOT), N, current, False, True, True, GAINS)
                b.driving(str(ROOT))
                banks.append(b)
            roads = terrain(current + 4, 0.8)
            selected = [roads[j] for j in (i, 8 + i, 3 if i % 2 else 12)]
            plans.extend(selected)
            banks[-1].transitions(str(ROOT), json.dumps(list(map(normalize, selected))))
        manifest(z / "terrain.jsonl", plans)
        scale = torch.tensor(
            [0.27, 0.27, 0.18, 0.18, 0.26, 0.35, 0.3, 0.22, 0.5, 0.45, 0.25, 0.5, 0.55, 0.65, 0.55, 0.45]
        )
        baseline = np.zeros(16, "f")
    elif refine:
        p.changing()
        scale = torch.tensor(
            [
                0.045,
                0.17,
                0.12,
                0.25,
                0.13,
                0.42,
                0.055,
                0.16,
                0.12,
                0.16,
                0.25,
                0.08,
                0.026,
                0.08,
                0.25,
                0.2,
                0.31,
                0.7,
                2.0,
                0.035,
                0.20,
                0.22,
                0.08,
                0.4,
            ]
        )
        baseline = w[-24:]
        w = w[:-24]
    elif change:
        p.changing()
        scale = torch.tensor([0.5, 0.45, 1.0, 0.05, 0.3, 0.25, 0.12, 0.5])
        baseline = np.zeros(8, "f")
    elif w.size == 74641:
        baseline = np.r_[w[-12:], np.zeros(4, "f")]
        baseline[6:8] *= 0.45
        baseline[10] *= 0.45
        w = w[:-12]
    else:
        w[: 256 * 160].reshape(256, 160)[:, 151:154] = 0
        w = np.r_[w, np.float32(36 / 1.76)]
        p.warm = True
        scale = torch.tensor([0.085, 0.6, 0.28, 0.25, 0.3, 0.72, 0.24, 0.30, 0.5, 0.6, 0.8, 0.15])
        baseline = np.zeros(len(scale), "f")
    theta = nn.Parameter(torch.tensor(baseline) / scale)
    log_std = nn.Parameter(torch.full_like(theta, np.log(0.45)))
    opt = torch.optim.Adam([dict(params=[theta], lr=0.049), dict(params=[log_std], lr=0.013)])
    noise = np.zeros((N, 800, 4), "f")
    cfg = np.zeros((N, 7), "f")
    updates = []
    for i in range(1, count + 1):
        with torch.no_grad():
            old = theta.clone()
            std = log_std.exp()
            eps = torch.randn(N // 2, len(scale))
            zeta = torch.stack((eps, -eps), 1).flatten(0, 1)
            latent = old + zeta * std
            wbatch = np.c_[np.tile(w, (N, 1)), (latent * scale).numpy()]
        if p.warm:
            wbatch = np.pad(wbatch, ((0, 0), (0, 4)))
        level = min(1.0, 0.5 + 0.5 * i / 80) if p.warm else 1.0
        if transitions:
            p = banks[(i - 1) % len(banks)]
        b = p.rollout(wbatch, False, noise, cfg, 800, level, False)
        m = b[:, :, 2 * S + 8 :]
        pay = reward_drive(b)
        # Keep steady driving and braking visible even when the ball is already near centre.
        live = m[:, :, 0] / 0.02
        extra = live * (
            7 * np.exp(-m[:, :, 5] / 0.6)
            + 3 * np.exp(-m[:, :, 6] / 0.25)
            + 4 * np.exp(-m[:, :, 2] / 0.022**2)
        )
        if p.warm:
            extra = live * (5 / (1 + m[:, :, 5] * 2) + 3.5 / (1 + m[:, :, 6] * 5))
        if change:
            extra = live * (
                15 * np.exp(-m[:, :, 5] / 0.85)
                + 2 * np.exp(-m[:, :, 6] / 0.4)
                + 1.5 * np.exp(-m[:, :, 2] / 0.04**2)
            )
        score = (pay + extra).sum(1) / 800
        if refine:
            # Fine tuning includes continuous speed tracking and peak excursions.
            score += (live * (8 * np.exp(-m[:, :, 5] / 0.8) + 3 * np.exp(-m[:, :, 2] / 0.065**2))).mean(1)
            score += 2 * np.exp(-np.square(m[:, :, 3].max(1) / 0.08))
        adv = torch.tensor(score.reshape(-1, 2))
        adv = (adv - adv.mean(1, keepdim=True)).reshape(-1)
        adv = adv.clamp(-0.18, 0.18)
        adv = adv / (adv.std() + 1e-6)
        for _ in range(4):
            newstd = log_std.exp()
            ratio = (
                ((zeta.square() - ((latent - theta) / newstd).square()) * 0.5 + std.log() - log_std)
                .sum(1)
                .exp()
            )
            loss = -torch.minimum(ratio * adv, ratio.clamp(0.8, 1.2) * adv).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            with torch.no_grad():
                log_std.clamp_(np.log(0.05), np.log(0.65))
                kl = (
                    log_std
                    - std.log()
                    + 0.5 * (std.square() + (old - theta).square()) / log_std.exp().square()
                    - 0.5
                ).sum()
                if kl > 0.1:
                    break
        delta = (theta.detach() * scale).numpy()
        updates.append(
            dict(
                batch=i,
                seed=seed,
                steps=int((m[:, :, 0] > 0).sum()),
                level=level,
                finished=int((m[:, :, 1] == 1).sum()),
                reward=score.mean(),
                sigma=float(log_std.detach().exp().mean()),
                kl=float(kl),
                seconds=time.monotonic() - start,
                **dict(zip([f"z{j}" for j in range(len(delta))], delta)),
            )
        )
        if i % 40 == 0 or i == count:
            np.save(z / f"actor-{i}.npy", np.r_[w, delta])
            print(i, np.round(delta, 3), round(float(score.mean()), 3), flush=True)
    write(z / "updates.tsv", updates)


if __name__ == "__main__":
    train(
        Path(sys.argv[1]),
        Path(sys.argv[2]),
        int(sys.argv[3]),
        int(sys.argv[4]),
        len(sys.argv) > 5 and sys.argv[5] == "transitions",
    )
