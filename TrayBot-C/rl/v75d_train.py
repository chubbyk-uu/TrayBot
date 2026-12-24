"""训练额外观测的首层权重。只以末批 EMA 作为预先约定的候选。"""

import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch
from e6 import digest, write
from v7 import init
from v74 import Grid
from v75d import BASE, MEMORY, model
from v75d_course import (
    BUDGET,
    HORIZON,
    LANES,
    PERIOD,
    ROADS,
    SEED,
    Sampler,
    score,
    specs,
)
from v752 import Average

WARM = 32
STD = [0.08, 0.1, 0.018, 0.022]


def train(
    out,
    batches,
    *,
    make_model=model,
    make_plan=specs,
    features=MEMORY,
    version="7.5-D",
    seed=SEED,
    budget=BUDGET,
    initial_lr=None,
    reward_fn=score,
    diagnostics=None,
):
    out.mkdir()
    init(seed)
    rng = np.random.default_rng(seed)
    m = make_model()
    m.reward_fn = reward_fn
    base = np.load(BASE)
    with torch.no_grad():
        m.actor.log_std.copy_(torch.tensor(STD, device=m.device).log())
    initial = m.actor.export()
    avg = Average(initial)
    grid = Grid()
    history = []
    plans = []
    first = True
    t0 = time.monotonic()
    sampling = 0.0
    for i in range(1, batches + 1):
        if (i - 1) % PERIOD == 0:
            plan = make_plan((i - 1) // PERIOD)
            plans.append(plan)
            sampler = Sampler(plan)
        std = m.actor.log_std.exp().detach().cpu().numpy()
        noise = rng.standard_normal((LANES, HORIZON, 4), dtype="f") * std
        start = time.monotonic()
        b = sampler.sample(m.actor.export(), noise, grid)
        sampling += time.monotonic() - start
        frac = max(0.0, (i - WARM) / (budget - WARM))
        lr = 0.00003 + 0.00009 * (1 - frac)
        if initial_lr is not None:
            lr = initial_lr * (1 - 0.75 * frac)
        info = m.update(
            b,
            frac,
            actor_lr=0 if i <= WARM else lr,
            kl_stop=0.015,
        )
        raw = m.actor.export()
        np.testing.assert_array_equal(raw[: len(base)], base)
        if i <= WARM:
            np.testing.assert_array_equal(raw, initial)
            if i == WARM:
                for p in m.actor.parameters():
                    m.opt.state.pop(p, None)
        avg.update(raw)
        z = b[..., -28:]
        if first and (z[..., 1] > 1).any():
            j, k = np.argwhere(z[..., 1] > 1)[0]
            np.savez_compressed(
                out / "failure.npz", batch=i, lane=j, trace=b[j, : k + 1]
            )
            first = False
        row = {
            "batch": i,
            "seconds": time.monotonic() - t0,
            "sampling": sampling,
            "norm": np.linalg.norm(raw[len(base) :]),
            **info,
        }
        for name, subset in (("road", z[:ROADS]), ("flat", z[ROADS:])):
            row[name + "_reset"] = (subset[..., 1] > 0).sum()
            row[name + "_fail"] = (subset[..., 1] > 1).sum()
            row[name + "_speed"] = subset[..., 5].mean()
            row[name + "_ball"] = np.sqrt(subset[..., 2].mean()) * 1000
        for j, k in enumerate(("park", "script", "standard", "sport")):
            row[k] = (z[ROADS:, :, 21] == j).sum()
        if features != MEMORY:
            sport = z[ROADS:, :, 21] == 3
            row["sport_reset"] = (sport & (z[ROADS:, :, 1] > 0)).sum()
            row["sport_fail"] = (sport & (z[ROADS:, :, 1] > 1)).sum()
            row["sport_rim_ticks"] = (sport & (z[ROADS:, :, 10] > 0)).sum()
            row["motion_rms"] = np.sqrt(np.mean(b[..., -36:-32] ** 2))
            row["change"] = np.linalg.norm(raw - initial)
        if diagnostics is not None:
            row.update(diagnostics(plan, b))
        history.append(row)
        if i % 300 == 0 or i == batches:
            np.save(out / f"ema-{i}.npy", avg.weights)
            print(i, round(row["seconds"], 1), row["norm"], row["kl"], flush=True)
    write(out / "updates.tsv", history)
    (out / "course.jsonl").write_text("".join(json.dumps(p) + "\n" for p in plans))
    np.save(out / "actor.npy", avg.weights)
    np.save(out / "raw.npy", raw)
    cfg = {
        "version": version,
        "features": features,
        "seed": seed,
        "batches": batches,
        "steps": batches * LANES * HORIZON,
        "seconds": time.monotonic() - t0,
        "std": STD,
        "warm": WARM,
        "parent": digest(BASE),
        "actor": digest(out / "actor.npy"),
    }
    (out / "config.json").write_text(json.dumps(cfg, indent=2) + "\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--batches", type=int, default=BUDGET)
    args = p.parse_args()
    train(args.out, args.batches)
