"""每阶段一个独立目录，末批关探索复测，原始参数只用于下一阶段续训。"""

import argparse
from pathlib import Path
import json
import time
import numpy as np

from e6 import write, digest
from v7 import init, N, T
from v7_a import evaluate, parked, pool as standing, summary
from v7_dev import flat, sample
from v71 import Agent, pool, M

BUDGET = {1: 3256, 2: 9765}


def lanes(stage, seed):
    # Rotate the geometry assignment so each task sees every combination.
    banks = []
    for k in range(1 if stage == 1 else 10):
        specs = []
        for i in range(N):
            task = 0 if i < (10 if stage == 1 else 6) else 1 if i < (20 if stage == 1 else 18) else 2
            case = dict(kind="flat", speed=1.2, seed=seed + 400000 * k + i, task=task)
            if stage == 2:
                j = (k + i) % 10
                case.update(
                    height=630 + 100 * (j // 2), mode=("fixed_mass", "linear_density")[j % 2], sport=i >= 21
                )
            specs.append(case)
        banks.append(specs)
    return banks


def train(out, stage, seed, source):
    out.mkdir()
    init(seed)
    count = BUDGET[stage]
    rng = np.random.default_rng(seed)
    if stage == 1:
        assert source is None
        agent = Agent()
    else:
        meta = json.loads((source / "config.json").read_text())
        assert meta["stage"] == 1 and meta["updates"] == BUDGET[1]
        agent = Agent(np.load(source / "net.npy"))
        assert np.array_equal(agent.actor.export(), np.load(source / "actor.npy"))
    banks = lanes(stage, seed)
    config = dict(
        stage=stage,
        seed=seed,
        updates=count,
        steps=count * N * T,
        previous=digest(source / "net.npy") if source else None,
        banks=banks,
    )
    (out / "config.json").write_text(json.dumps(config, indent=2) + "\n")
    workers = [pool(specs) for specs in banks]
    dev = standing(train=False)
    curve, screen = [], []
    first = True
    start = time.monotonic()
    for i in range(1, count + 1):
        ratio = i / count
        bank = ((i - 1) // 32) % len(workers)
        level = min(1.0, 0.12 + ratio * 1.45) if stage == 1 else min(1.0, 0.15 + ratio * 2.1)
        soft = stage == 1 and i <= 300
        noise = rng.standard_normal((N, T, 4), dtype="f") * agent.actor.std().detach().cpu().numpy()
        b = workers[bank].rollout(agent.actor.export(), noise, stage, level, 800, soft)
        stats = agent.update(b, ratio)
        m = b[:, :, M:]
        end = m[..., 1]
        if first and (end > 1).any():
            j, k = np.argwhere(end > 1)[0]
            np.savez_compressed(out / "first-failure.npz", batch=i, lane=j, trace=b[j, : k + 1])
            first = False
        curve.append(
            dict(
                batch=i,
                bank=bank,
                level=level,
                soft=soft,
                seconds=time.monotonic() - start,
                finished=(end == 1).sum(),
                tilt=(end == 2).sum(),
                rim=(end == 4).sum(),
                other=((end > 1) & (end != 2) & (end != 4)).sum(),
                speed=m[10 if stage == 1 else 6 :, :, 5].mean(),
                yaw=m[10 if stage == 1 else 6 :, :, 6].mean(),
                ball_mm=np.sqrt(m[..., 2].mean()) * 1000,
                saturation=m[..., 11].mean(),
                **stats,
            )
        )
        if i == 1 or i % 500 == 0 or i == count:
            w = agent.actor.export()
            np.save(out / f"checkpoint-{i}.npy", w)
            st = summary(evaluate(dev, w, i))
            cases = flat()[:6] if stage == 1 else flat()
            rows, _, _ = sample(cases, ("v71", 50, w))
            screen.append(
                dict(
                    batch=i,
                    stand=st["passed"],
                    duration=st["seconds"],
                    worst=st["worst"],
                    n=len(rows),
                    finished=sum(r["end"] == "time" for r in rows),
                    passed=sum(r["pass"] for r in rows),
                    top_speed_mae=rows[-3]["speed_mae"],
                    top_peak=rows[-3]["ball_peak_mm"],
                    kl=stats["kl"],
                    sigma=stats["wheel"],
                    seconds=curve[-1]["seconds"],
                )
            )
            print(screen[-1], flush=True)
    np.save(out / "net.npy", agent.actor.flat())
    np.save(out / "actor.npy", w)
    write(out / "updates.tsv", curve)
    write(out / "screen.tsv", screen)
    stand = []
    parks = []
    for half in [False, True]:
        stand.extend(evaluate(standing(train=False, half=half), w, count, half, out))
        parks.append(parked(w, half, out))
    write(out / "stand.tsv", stand)
    write(out / "park.tsv", parks)
    print("park", [(r["duration"], r["net_mm"], r["pitch_deg"]) for r in parks])
    print("steps", N * T * count, "seconds", curve[-1]["seconds"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("stage", type=int, choices=BUDGET)
    parser.add_argument("seed", type=int)
    parser.add_argument("--source", type=Path)
    a = parser.parse_args()
    train(a.out, a.stage, a.seed, a.source)
