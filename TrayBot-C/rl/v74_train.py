"""Paired runs. Last checkpoint only for formal evaluation."""

import argparse
import json
import time
from pathlib import Path

import numpy as np
from e6 import digest, write
from v7 import init
from v72_train import BUDGET
from v73_train import TASKS, screen
from v74 import EXTENDED, WORLD, Grid, Sampler, agent, engine, expand


def train(args):
    out = args.out
    out.mkdir()
    stage = 2 if args.source else 1
    steps = args.batches or BUDGET[stage]
    flags = args.features
    if flags == WORLD and (args.shaping or (args.wide and not args.source)):
        raise ValueError("V7.5 only allows --wide as a Stage 2 contrast")
    if args.calibrated and not (flags == WORLD and args.wide and args.grid and stage == 2):
        raise ValueError("--calibrated requires V7.5 Stage 1, --features 35 --wide --grid")
    if args.stabilize and (not args.calibrated or args.banks != 1):
        raise ValueError("--stabilize requires --calibrated and one bank")
    w = None
    if args.source:
        src = json.loads((args.source / "config.json").read_text())
        if src["features"] != (WORLD if flags == WORLD else flags & 7) or src["stage"] != 1:
            raise ValueError("incompatible Stage 1 observations or servo")
        w = np.load(args.source / "actor.npy")
        if flags & EXTENDED:
            w = expand(w)
    cfg = dict(
        vars(args),
        stage=stage,
        updates=steps,
        steps=steps * 6144,
        version="7.5.1" if args.calibrated else "7.5" if flags == WORLD else "7.4",
        previous=digest(args.source / "actor.npy") if w is not None else None,
    )
    if args.stabilize:
        from v752 import ALPHA, START, Average, schedule
        average = Average(w)
        cfg.update(version="7.5.2", ema=ALPHA, warm_batches=START, final_actor="ema")
    (out / "config.json").write_text(json.dumps(cfg, default=str, indent=2) + "\n")
    init(args.seed)
    rng = np.random.default_rng(args.seed)
    model = agent(flags, w, args.shaping, wide=args.wide)
    if args.calibrated:
        from v751 import monitor, reward
        model.reward_fn = reward
    sim = Sampler(stage, args.seed, flags, args.banks)
    grid = Grid() if args.grid and stage == 2 else None
    logs, dev, checks, cover = [], [], [], []
    count = np.zeros((4, 6), dtype=int)
    t0 = time.monotonic()
    sim_s = 0
    first = True
    for i in range(1, steps + 1):
        frac = i / BUDGET[stage]
        level = min(1.0, 0.12 + 1.45 * frac if stage == 1 else 0.25 + 0.75 * frac / 0.18)
        std = model.actor.log_std.exp().detach().cpu().numpy()
        noise = rng.standard_normal((24 * args.banks, 256 // args.banks, 4), dtype="f") * std
        t = time.monotonic()
        b = sim.sample(model.actor.export(), noise, level, stage == 1 and i <= 150, grid)
        sim_s += time.monotonic() - t
        opts = schedule(i) if args.stabilize else {}
        info = model.update(b, frac, **opts)
        if args.stabilize:
            raw = model.actor.export()
            average.update(raw)
            if i in (steps - 100, steps - 50):
                np.save(out / f"checkpoint-{i}.npy", average.weights)
                np.save(out / f"raw-{i}.npy", raw)
        if grid:
            grid.update(b)
        m = b[..., -28:]
        end = m[..., 1]
        if first and (end > 1).any():
            j, k = np.argwhere(end > 1)[0]
            np.savez_compressed(out / "failure.npz", batch=i, trace=b[j, : k + 1])
            first = False
        task = m[..., 21]
        for k in range(4):
            mask = task == k
            count[k] += [
                mask.sum(),
                (mask & (m[..., 26] == 1)).sum(),
                (mask & (end == 1)).sum(),
                (mask & (end == 2)).sum(),
                (mask & (end == 4)).sum(),
                (mask & (end > 1)).sum(),
            ]
        high = (b[..., 27] * 3 >= 2.8) & (abs(b[..., 28]) >= 0.5)
        logs.append(
            dict(
                batch=i,
                seconds=time.monotonic() - t0,
                sampling=sim_s,
                tilt=(end == 2).sum(),
                rim=(end == 4).sum(),
                high=high.sum(),
                high_actual=((m[..., 19] >= 2.8) & high).sum(),
                speed=m[..., 5].mean(),
                yaw=m[..., 6].mean(),
                ball_mm=np.sqrt(m[..., 2].mean()) * 1000,
                **info,
            )
        )
        if i % 500 == 0 or i == steps:
            if args.stabilize:
                w = average.weights
                np.save(out / f"raw-{i}.npy", raw)
            else:
                w = model.actor.export()
            np.save(out / f"checkpoint-{i}.npy", w)
            summary, rows = screen(w, i, engine=engine(flags))
            if args.calibrated:
                write(out / f"monitor-{i}.tsv", monitor(w, i))
            checks.append(summary)
            dev.extend(rows)
            print(summary, flush=True)
            if grid:
                cover.extend(
                    {"batch": i, "cell": k, "frames": grid.count[k], "mastery": g, "p": p}
                    for k, (g, p) in enumerate(
                        zip(grid.mastery.flat, np.diff(np.r_[0, grid.cdf()]))
                    )
                )
    np.save(out / "actor.npy", w)
    for name, rows in [("updates", logs), ("screen", checks), ("dev", dev), ("grid", cover)]:
        if rows:
            write(out / (name + ".tsv"), rows)
    write(
        out / "tasks.tsv",
        [
            dict(
                task=name,
                **dict(zip(["frames", "started", "complete", "tilt", "rim", "early"], row)),
            )
            for name, row in zip(TASKS, count)
        ],
    )
    print("elapsed", time.monotonic() - t0, "sampling", sim_s)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("seed", type=int)
    p.add_argument("--source", type=Path)
    p.add_argument("--banks", type=int, default=1, choices=[1, 8])
    p.add_argument("--batches", type=int, default=0)
    p.add_argument("--features", type=int, default=3, choices=[*range(8), 11, 27, WORLD])
    p.add_argument("--wide", action="store_true")
    p.add_argument("--grid", action="store_true")
    p.add_argument("--shaping", action="store_true")
    p.add_argument("--calibrated", action="store_true")
    p.add_argument("--stabilize", action="store_true")
    train(p.parse_args())
