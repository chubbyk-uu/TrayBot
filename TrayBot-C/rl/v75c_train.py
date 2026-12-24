"""V7.5-C 单种子地形训练。末批导出 EMA，再沿用 V7.5.3 的离线驻车标定。"""

import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch
from e6 import digest, write
from v7 import init
from v72_train import stationary
from v74 import WORLD, Grid, agent, engine
from v75c import INTERVAL, ROADS, SEED, TOTAL, Course, course
from v751 import monitor, reward
from v752 import ALPHA, Average
from v753 import BASE, RETENTION, calibrate, compare

STD = [0.035, 0.060, 0.017, 0.020]
WARM = 50


def train(out, seed, source, batches):
    out.mkdir()
    init(seed)
    rng = np.random.default_rng(seed)
    w = np.load(source / "actor.npy")
    cfg = {
        "stage": 3,
        "version": "7.5-C",
        "features": WORLD,
        "seed": seed,
        "steps": batches * 6144,
        "previous": digest(source / "actor.npy"),
        "initial_std": STD,
        "critic_warmup": WARM,
        "interval": INTERVAL,
        "flat_lanes": 24 - ROADS,
        "ema": ALPHA,
        "retention": RETENTION,
    }
    (out / "config.json").write_text(json.dumps(cfg, indent=2) + "\n")
    model = agent(WORLD, w)
    model.reward_fn = reward
    with torch.no_grad():
        model.actor.log_std.copy_(torch.tensor(STD, device="cuda").log())
    average = Average(w)
    grid = Grid()
    logs, course_log, coverage, parking = [], [], [], []
    t0 = time.monotonic()
    sampling = 0
    first = True
    for i in range(1, batches + 1):
        if (i - 1) % INTERVAL == 0:
            level, specs = course(seed, (i - 1) // INTERVAL)
            sim = Course(specs)
            course_log.append({"batch": i, "level": level, "specs": specs})
        std = model.actor.log_std.exp().detach().cpu().numpy()
        noise = rng.standard_normal((24, 256, 4), dtype="f") * std
        start = time.monotonic()
        b = sim.sample(model.actor.export(), noise, grid)
        sampling += time.monotonic() - start
        frac = max(0.0, (i - WARM) / (TOTAL - WARM))
        lr = 0 if i <= WARM else 1.0e-5 + 3.0e-5 * (1 - frac)
        info = model.update(b, frac, actor_lr=lr, kl_stop=0.015)
        raw = model.actor.export()
        if i <= WARM:
            np.testing.assert_array_equal(w, raw)
            if i == WARM:
                for p in model.actor.parameters():
                    model.opt.state.pop(p, None)
        average.update(raw)
        m = b[..., -28:]
        end = m[..., 1]
        if first and (end > 1).any():
            j, k = np.argwhere(end > 1)[0]
            np.savez_compressed(
                out / "failure.npz", batch=i, lane=j, trace=b[j, : k + 1]
            )
            first = False
        log = {
            "batch": i,
            "level": level,
            "seconds": time.monotonic() - t0,
            "sampling": sampling,
            **info,
        }
        for key, chunk in [("road", m[:ROADS]), ("flat", m[ROADS:])]:
            for reason, code in [("time", 1), ("tilt", 2), ("rim", 4)]:
                log[f"{key}_{reason}"] = (chunk[..., 1] == code).sum()
            log[key + "_other"] = (
                (chunk[..., 1] > 1) & ~np.isin(chunk[..., 1], [2, 4])
            ).sum()
            log[key + "_ball_mm"] = np.sqrt(chunk[..., 2].mean()) * 1000
            log[key + "_speed"] = chunk[..., 5].mean()
            log[key + "_yaw"] = chunk[..., 6].mean()
        for j, name in enumerate(("park", "track", "standard", "sport")):
            log[name] = (m[ROADS:, :, 21] == j).sum()
        log["long_park"] = m[ROADS:, :, 22].sum()
        logs.append(log)
        if i % 1000 == 0 or i == batches:
            v = average.weights
            np.save(out / f"checkpoint-{i}.npy", v)
            write(out / f"monitor-{i}.tsv", monitor(v, i))
            parking.append(
                {"batch": i, **stationary(v, park=True, evaluate=engine(WORLD))[0]}
            )
            coverage.extend(
                {"batch": i, "cell": j, "steps": n} for j, n in enumerate(grid.count)
            )
            print(i, round(log["seconds"], 2), log["kl"], flush=True)
    write(out / "updates.tsv", logs)
    write(out / "parking.tsv", parking)
    write(out / "coverage.tsv", coverage)
    (out / "course.jsonl").write_text("".join(json.dumps(c) + "\n" for c in course_log))
    np.save(out / "raw.npy", raw)
    v = average.weights
    final = calibrate(v, [RETENTION] * 4)
    write(out / "static.tsv", compare(v, final))
    for name, params in [("ema", v), ("park", final)]:
        folder = out / name
        folder.mkdir()
        np.save(folder / "actor.npy", params)
        cfg.update(final_actor=name, actor_sha256=digest(folder / "actor.npy"))
        (folder / "config.json").write_text(json.dumps(cfg, indent=2) + "\n")
    print(batches * 6144, round(time.monotonic() - t0, 2), cfg["actor_sha256"])


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--seed", type=int, default=SEED)
    p.add_argument("--source", type=Path, default=BASE)
    p.add_argument("--batches", type=int, default=TOTAL)
    args = p.parse_args()
    train(args.out, args.seed, args.source, args.batches)
