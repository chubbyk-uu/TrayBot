"""探索对照。每局抽一次共享系数，只对这一对系数计一次似然。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import sys
import time
import numpy as np
import torch
from e6 import check, write
from v6_pool import cases
from v6 import run
from v6_train import Agent, SEEDS, BUDGET, rewards


def sample(item):
    c, hz, w, g = item
    w = w.copy()
    w[-2:] = g
    b = run([c], hz, w, jobs=1)
    return b.rows[0], float(rewards(b).sum())


def update(center, draws, scale, returns):
    old = torch.tensor(center, dtype=torch.float64)
    actions = torch.tensor(draws, dtype=torch.float64)
    mu = old.clone().requires_grad_()
    y = torch.tensor(returns, dtype=torch.float64)
    # Antithetic pairing shares the plant and all sensor draws within each pair.
    delta = y - y.mean(1, keepdim=True)
    adv = delta / (delta.square().mean().sqrt() + 1e-7)

    def density(u):
        return -0.5 * ((actions - u) / scale).square().sum(-1)

    for _ in range(5):
        ratio = (density(mu) - density(old)).exp()
        obj = torch.minimum(ratio * adv, ratio.clamp(0.8, 1.2) * adv).mean()
        g = torch.autograd.grad(obj, mu)[0]
        mu = (mu + 0.10 * scale * g / g.norm().clamp_min(1e-8)).detach().requires_grad_()
        if (mu - old).norm() > 0.32 * scale:
            break
    # Enforce the KL radius even when the final gradient step crosses it.
    if (mu - old).norm() > 0.4 * scale:
        mu = old + (mu - old) * (0.4 * scale / (mu - old).norm())
    kl = 0.5 * ((mu - old) / scale).square().sum().item()
    return mu.detach().numpy(), kl


def train(out, hz, seed):
    d = out / f"{hz}-{seed}"
    d.mkdir()
    a = Agent(seed, "zero", hz)
    rng = np.random.default_rng(seed + 30000)
    plan = cases(seed, BUDGET * 12)
    logs = []
    start = time.monotonic()
    with ThreadPoolExecutor(12) as ex, (d / "rows.jsonl").open("x") as f:
        for step in range(BUDGET):
            part = plan[step * 12 : step * 12 + 12]
            if step < 16:
                scale = 0.43 - 0.019 * step
                old = a.net.flat()[-2:].copy()
                eps = rng.standard_normal((12, 1, 2))
                draws = old + scale * np.concatenate([eps, -eps], 1)
                pairs = [
                    (c, hz, a.net.flat(), g) for c, pair in zip(part, draws, strict=True) for g in pair
                ]
                rows, ret = zip(*ex.map(sample, pairs))
                val, kl = update(old, draws, scale, np.array(ret).reshape(-1, 2))
                check(np.isfinite(val).all() and kl <= 0.081, "参数更新异常")
                with torch.no_grad():
                    a.net.skip.weight.copy_(torch.tensor(val).view(1, 2))
                detail = dict(kl=kl, draws=draws.tolist(), returns=ret)
            else:
                a.prepare(step)
                noise = np.random.default_rng(seed + 20000 + step).standard_normal(
                    (12, 16 * hz, 4), dtype="f"
                )
                b = run(part, hz, a.net.flat(), noise * a.std, jobs=12)
                detail = a.learn(b, seed + step)
                rows = b.rows
            print(json.dumps(dict(batch=step + 1, rows=rows, detail=detail)), file=f)
            pos, vel = a.net.flat()[-2:]
            logs.append(
                dict(
                    hz=hz,
                    run=seed,
                    batch=step + 1,
                    episodes=len(rows),
                    elapsed=time.monotonic() - start,
                    position=pos,
                    velocity=vel,
                    kl=detail["kl"],
                    passed=sum(r["pass"] for r in rows),
                    failed=sum(r["end"] != "time" for r in rows),
                    steps=sum(r["decisions"] for r in rows),
                )
            )
            if (step + 1) % 8 == 0:
                np.save(d / f"episode-{step + 1}.npy", a.net.flat())
    write(d / "episode.tsv", logs)
    print(logs[-1], flush=True)


if __name__ == "__main__":
    out = Path(sys.argv[1])
    out.mkdir(exist_ok=True)
    for seed in SEEDS:
        for hz in (50, 100):
            if not (out / f"{hz}-{seed}" / "episode.tsv").exists():
                train(out, hz, seed)
