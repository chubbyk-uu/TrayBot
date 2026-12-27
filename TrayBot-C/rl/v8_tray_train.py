"""冻结 8050，单种子训练自由球 SAC 托盘。只在换组边界恢复。"""

import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
import v8_tray as tr
from v7 import init
from v8_stop import parent, restore, snapshot
from v8_tray_eval import PROTOCOL, screen
from v76pure_sample import Sampler, inputs, metrics
from v76tray_joint import plan

clock = time.monotonic


def record(path, row):
    with path.open("a") as f:
        print(json.dumps(row, allow_nan=False), file=f)


def run(out, smoke=False, resume=False):
    start = clock()
    seed = tr.SEED + int(smoke) * 100_000
    init(seed)
    rng = np.random.default_rng(seed)
    drive = parent(8050)
    net = tr.SAC()
    first, prior = 1, 0.0
    nxt = live = None
    protocol = PROTOCOL
    if resume:
        protocol = json.loads((out / "config.json").read_text()).get("protocol", 1)
        replay, ema, d = restore(out / "resume.pt", net, rng, tr.Replay)
        assert d["phase"] == "tray" and d["seed"] == seed and not smoke
        first, prior = d["batch"] + 1, d["elapsed"]
    else:
        out.mkdir()
        replay = tr.Replay(tr.CAPACITY)
        ema = net.actor.native()[0].copy()
        np.save(out / "initial.npy", ema)
        record(
            out / "config.json",
            {
                "seed": seed,
                "protocol": protocol,
                "smoke": smoke,
                "device": torch.cuda.get_device_name(),
                "torch": str(torch.__version__),
                "parent": 8050,
                "mean_dims": [200, 256, 128, 2],
                "critic_state": tr.STATE,
                "capacity": tr.CAPACITY,
                "warm": tr.WARM,
                "updates": tr.UPDATES,
                "size": tr.SIZE,
                "steps": 6144,
                "quiet": tr.QUIET,
                "cold": tr.COLD,
                "cruise": tr.CRUISE,
                "gamma": sac.GAMMA,
                "ema": sac.EMA,
                "lr": sac.rates(1).tolist(),
                "batches": 51 if smoke else tr.TOTAL,
            },
        )
    weights = net.actor.native()
    for j in range(first, (51 if smoke else tr.TOTAL) + 1):
        if j % 50 == 1:
            specs = plan(j // 50, base=seed)
            record(out / "course.jsonl", {"batch": j, "specs": specs})
            pool = Sampler(specs)
        noise = rng.standard_normal((48, 128, 4), dtype="f")
        t = clock()
        rows, extra = sac.sample(
            pool, weights, noise, tr.bounds(j), bank_end=j % 50 == 0, frozen=drive
        )
        sampled = clock()
        data = tr.pack(rows, extra, j)
        x, m = inputs(rows), metrics(rows)
        np.testing.assert_array_equal(x["action"][..., :2], x["mean"][..., :2])
        if smoke:
            valid = m["end"][:, :-1] == 0
            np.testing.assert_array_equal(extra[:, :-1, 4:][valid], x["tray"][:, 1:][valid])
            if j % 50 != 1:
                np.testing.assert_array_equal(nxt[live], x["tray"][live, 0])
            nxt, live = extra[:, -1, 4:].copy(), m["end"][:, -1] == 0
        replay.add(data)
        log = net.update(replay, j, tr.UPDATES, tr.SIZE) if j > tr.WARM else {}
        weights = net.actor.native()
        if not all(np.isfinite(a).all() for a in weights):
            raise FloatingPointError("nonfinite actor")
        ema += (weights[0] - ema) * sac.EMA
        row = dict(
            batch=j,
            sample_s=sampled - t,
            learn_s=clock() - sampled,
            elapsed=prior + clock() - start,
            reward=float(data[:, tr.R].mean()),
            fail=int((m["end"] > 1).sum()),
            timeouts=int((m["end"] == 1).sum()),
            latched=float(m["parked"].mean()),
            ball_mm=float(1000 * m["ball_rms"].mean()),
            age_max=int(m["age"].max()),
            **log,
        )
        record(out / "updates.jsonl", row)
        if j % 50 == 0:
            np.save(out / f"ema-{j:04d}.npy", ema)
            snapshot(
                out / "resume.pt",
                net,
                replay,
                ema,
                rng,
                "tray",
                j,
                seed=seed,
                elapsed=row["elapsed"],
            )
            print(
                j, row["elapsed"], row["fail"], row["latched"], row["ball_mm"], row["q"], flush=True
            )
            if (
                not smoke
                and (j % 500 == 0 or j == tr.TOTAL)
                and screen(out, j, drive, ema, protocol)
            ):
                break
    np.save(out / "last.npy", ema)
    record(
        out / "done.json",
        {"batch": j, "elapsed": prior + clock() - start, "peak": torch.cuda.max_memory_allocated()},
    )
    print(row)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--smoke", action="store_true")
    p.add_argument("--resume", action="store_true")
    a = p.parse_args()
    run(a.out, a.smoke, a.resume)
