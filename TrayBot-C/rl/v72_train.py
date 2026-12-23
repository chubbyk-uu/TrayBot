"""单种子分阶段训练。各阶段固定步数，重建 Critic，末批关探索独立复测。"""

import json
import sys
import time
from pathlib import Path

import numpy as np
from e6 import digest, write
from v7 import init
from v7_a import plan
from v7_dev import flat
from v72 import Agent, M, N, T, evaluate, lanes, pool

BUDGET = {1: 1628, 2: 4883}


def stationary(w, half=False, park=False, out=None, *, evaluate=evaluate):
    cases = []
    for row in np.zeros((1, 7)) if park else plan().astype(float):
        i, tilt, dx, dy, fx, fy, onset = row
        cases.append(
            {
                "kind": "flat",
                "test": "stand",
                "speed": 1.2,
                "seed": 150000000 + int(i),
                "ms": 128000 if park else 10000,
                "half": half,
                "tilt": tilt,
                "dx": dx,
                "dy": dy,
                "fx": fx,
                "fy": fy,
                "onset_ms": round(onset * 1000),
            }
        )
    rows, data = evaluate(cases, w)
    result = []
    for i, (r, x) in enumerate(zip(rows, data, strict=True)):
        n = r["counts"]["physics"]
        x = x[:n]
        # Match the previous 50 Hz, post-integration 24 second jitter window.
        f = x[20 * (1 + half) - 1 :: 20 * (1 + half)]
        if not len(f):
            f = x[-1:]
        lock = np.flatnonzero(x[:, 16])
        result.append(
            {
                "half": half,
                "case": i,
                "end": r["end"],
                "duration": r["duration_s"],
                "rms": r["ball_rms_mm"],
                "peak": r["ball_peak_mm"],
                "tilt": r["max_tilt_deg"],
                "net_mm": 1000 * np.linalg.norm(x[-1, 3:5]),
                "max_mm": 1000 * np.linalg.norm(x[:, 3:5], axis=1).max(),
                "pitch_deg": np.rad2deg(f[-1200:, 6].std()),
                "roll_deg": np.rad2deg(f[-1200:, 7].std()),
                "first_left": x[0, 18],
                "first_right": x[0, 19],
                "lock_s": lock[0] * 0.001 / (1 + half) if len(lock) else -1,
                "local_mm": x[-1, 17] * 1000,
            }
        )
        if out and (park or r["end"] != "time"):
            name = "park" if park else f"stand-{i}"
            np.savez_compressed(out / f"{name}-{int(half)}.npz", trace=x[:: 20 * (1 + half)])
    return result


def screen(w, stage, batch):
    st = stationary(w)
    fixtures = flat()[:6] if stage == 1 else flat()
    rows, _ = evaluate([c["spec"] for c in fixtures], w)
    return {
        "batch": batch,
        "stand": sum(q["end"] == "time" and q["rms"] < 10 for q in st),
        "worst": max(q["rms"] for q in st),
        "finished": sum(r["end"] == "time" for r in rows),
        "passed": sum(r["pass"] for r in rows),
        "n": len(rows),
        "speed": rows[-3]["speed_mae"],
        "yaw": rows[-2]["yaw_mae"],
        "peak": rows[-3]["ball_peak_mm"],
    }


def train(out, stage, seed, source=None):
    out.mkdir()
    init(seed)
    rng = np.random.default_rng(seed)
    if stage == 1:
        assert source is None
    else:
        meta = json.loads((source / "config.json").read_text())
        assert meta["stage"] == 1 and meta["updates"] == BUDGET[1]
    agent = Agent(np.load(source / "actor.npy") if source else None)
    specs = lanes(stage, seed)
    group = pool(specs)
    count = BUDGET[stage]
    cfg = {
        "stage": stage,
        "seed": seed,
        "previous": digest(source / "actor.npy") if source else None,
        "updates": count,
        "steps": count * N * T,
        "workers": N,
        "rollout": T,
        "lanes": specs,
    }
    (out / "config.json").write_text(json.dumps(cfg, indent=2) + "\n")
    logs, checks = [], []
    first = True
    start = time.monotonic()
    for i in range(1, count + 1):
        frac = i / count
        level = min(1.0, (0.12 + 1.45 * frac) if stage == 1 else (0.25 + 1.8 * frac))
        soft = stage == 1 and i <= 150
        std = agent.actor.log_std.exp().detach().cpu().numpy()
        noise = rng.standard_normal((N, T, 4), dtype="f") * std
        b = group.rollout(agent.actor.export(), noise, stage, level, 800, soft)
        info = agent.update(b, frac)
        m = b[..., M:]
        end = m[..., 1]
        if first and (end > 1).any():
            j, k = np.argwhere(end > 1)[0]
            np.savez_compressed(out / "first-failure.npz", batch=i, lane=j, trace=b[j, : k + 1])
            first = False
        logs.append(
            dict(
                batch=i,
                seconds=time.monotonic() - start,
                level=level,
                soft=soft,
                finished=(end == 1).sum(),
                tilt=(end == 2).sum(),
                rim=(end == 4).sum(),
                other=((end > 1) & (end != 2) & (end != 4)).sum(),
                speed=m[5:, :, 5].mean(),
                yaw=m[5:, :, 6].mean(),
                sat=m[..., 11].mean(),
                ball_mm=1000 * np.sqrt(m[..., 2].mean()),
                yaw_fraction=(b[..., 153] != 0).mean(),
                forward=(b[..., 152] > 0).mean(),
                reverse=(b[..., 152] < 0).mean(),
                **(
                    {"park_locked": (b[:5, :, 159] > 0).mean(), "drive_locked": (b[5:, :, 159] > 0).mean()}
                    if stage == 2
                    else {}
                ),
                **info,
            )
        )
        if i == 1 or i % 250 == 0 or i == count:
            w = agent.actor.export()
            np.save(out / f"checkpoint-{i}.npy", w)
            checks.append(screen(w, stage, i))
            print(checks[-1], flush=True)
    write(out / "updates.tsv", logs)
    write(out / "screen.tsv", checks)
    np.save(out / "actor.npy", w)
    for park in (False, True):
        scores = [row for h in (False, True) for row in stationary(w, h, park, out)]
        write(out / ("park.tsv" if park else "stand.tsv"), scores)
        if park:
            print("park", [(r["duration"], r["net_mm"], r["pitch_deg"]) for r in scores])
    print(
        "steps",
        count * N * T,
        "seconds",
        logs[-1]["seconds"],
        "turn fraction",
        np.mean([r["yaw_fraction"] for r in logs]),
    )


if __name__ == "__main__":
    train(
        Path(sys.argv[1]),
        int(sys.argv[2]),
        int(sys.argv[3]),
        Path(sys.argv[4]) if len(sys.argv) > 4 else None,
    )
