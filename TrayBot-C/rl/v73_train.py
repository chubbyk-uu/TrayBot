"""Single seed. Checkpoints are diagnostics only; gate the final policy."""

import json
import sys
import time
from pathlib import Path

import numpy as np
from e6 import digest, write
from v7 import ROOT, init
from v72 import M, N, T
from v72 import evaluate as legacy_evaluate
from v72_train import BUDGET, stationary
from v73 import Agent, evaluate, lanes, pool
from v73_trim import scan

TASKS = ("park", "track", "standard", "sport")


def screen(w, batch, legacy=False, *, engine=None):
    if engine is None:
        engine = legacy_evaluate if legacy else evaluate
    st = stationary(w, evaluate=engine)
    park = stationary(w, park=True, evaluate=engine)[0]
    plan = [
        {"kind": "flat", "speed": v, "seed": 390000000 + 4 * i + j, "maneuver": m, "yaw": yaw}
        for i, v in enumerate((0.3, 1.2, 1.9, 2.5, 3.0))
        for j, (m, yaw) in enumerate([("straight", 0.0), ("slalom", 0.5), ("slalom", -0.5), ("brake", 0.0)])
    ]
    rows, _ = engine(plan, w)
    tab = []
    for c, r in zip(plan, rows, strict=True):
        tab.append(
            dict(
                batch=batch,
                **c,
                end=r["end"],
                seconds=r["duration_s"],
                passed=r["pass"],
                speed_mae=r["speed_mae"],
                yaw_mae=r["yaw_mae"],
                stop=r["stop_mae"],
                ball_rms=r["ball_rms_mm"],
                peak=r["ball_peak_mm"],
                tilt=r["max_tilt_deg"],
            )
        )
    low, mid, *high = tab[::4]
    summary = {
        "batch": batch,
        "stand": sum(r["end"] == "time" and r["rms"] < 10 for r in st),
        "stand_worst": max(r["rms"] for r in st),
        "low_ok": low["passed"],
        "low": low["speed_mae"],
        "mid_ok": mid["passed"],
        "mid": mid["speed_mae"],
        "high": sum(r["passed"] for r in high),
        "fast_end": high[-1]["end"],
        "fast_mae": high[-1]["speed_mae"],
        "slalom": sum(r["passed"] for r in tab if r["maneuver"] == "slalom"),
        "brake": sum(r["passed"] for r in tab if r["maneuver"] == "brake"),
        "park_s": park["duration"],
        "net_mm": park["net_mm"],
        "max_mm": park["max_mm"],
        "pitch": park["pitch_deg"],
        "roll": park["roll_deg"],
        "mid_rms": mid["ball_rms"],
        "peak": max(r["peak"] for r in tab),
        "finished": sum(r["end"] == "time" for r in tab),
        "passed": sum(r["passed"] for r in tab),
    }
    return summary, tab


def train(out, stage, seed, source=None):
    out.mkdir()
    if stage == 1:
        assert source is None
    else:
        assert stage == 2 and source
        cfg = json.loads((source / "config.json").read_text())
        assert cfg["version"] == "7.3" and cfg["stage"] == 1 and cfg["updates"] == BUDGET[1]
        assert (source / "sha256.txt").exists()
        assert digest(source / "actor.npy") == next(
            line.split()[0]
            for line in (source / "sha256.txt").read_text().splitlines()
            if line.endswith("  actor.npy")
        )
    init(seed)
    rng = np.random.default_rng(seed)
    agent = Agent(np.load(source / "actor.npy") if source else None)
    specs = lanes(stage, seed)
    group = pool(specs)
    count = BUDGET[stage]
    cfg = {
        "version": "7.3",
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
    logs, checks, dev, points = [], [], [], []
    episodes = np.zeros((N, 4), dtype=np.int64)
    frames = episodes.copy()
    first = True
    if stage == 1:
        ref = np.load(ROOT / "reference/rl-v72/stage2/actor.npy")
        summary, table = screen(ref, "V7.2", True)
        checks.append(summary)
        dev.extend(table)
    start = time.monotonic()
    for i in range(1, count + 1):
        frac = i / count
        level = min(1.0, (0.12 + 1.45 * frac) if stage == 1 else (0.25 + 0.75 * frac / 0.18))
        soft = stage == 1 and i <= 150
        std = agent.actor.log_std.exp().detach().cpu().numpy()
        b = group.rollout(
            agent.actor.export(), rng.standard_normal((N, T, 4), dtype="f") * std, stage, level, 800, soft
        )
        info = agent.update(b, frac)
        m = b[..., M:]
        end = m[..., 1]
        task = m[..., 21]
        if first and (end > 1).any():
            j, k = np.argwhere(end > 1)[0]
            np.savez_compressed(out / "first-failure.npz", batch=i, lane=j, trace=b[j, : k + 1])
            first = False
        for q in range(4):
            episodes[:, q] += ((task == q) & (b[..., 162] > 0.095)).sum(1)
            frames[:, q] += (task == q).sum(1)
        drive = task != 0
        locked = b[..., 159] > 0

        def avg(z, mask):
            return z[mask].mean() if mask.any() else None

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
                speed=avg(m[..., 5], drive),
                yaw=avg(m[..., 6], drive),
                sat=m[..., 11].mean(),
                ball_mm=1000 * np.sqrt(m[..., 2].mean()),
                yaw_fraction=(b[..., 153] != 0).mean(),
                forward=(b[..., 152] > 0).mean(),
                reverse=(b[..., 152] < 0).mean(),
                park_locked=avg(locked, ~drive),
                drive_locked=avg(locked, drive),
                long_steps=m[..., 22].sum(),
                long_complete=((m[..., 22] > 0) & (end == 1)).sum(),
                action_change=m[..., 9].mean(),
                goal_slew=m[..., 23].mean(),
                torque_slew=m[..., 8].mean(),
                risk=m[..., 20].mean(),
                **info,
            )
        )
        if i == 1 or i % 500 == 0 or i == count:
            w = agent.actor.export()
            np.save(out / f"checkpoint-{i}.npy", w)
            summary, table = screen(w, i)
            checks.append(summary)
            dev.extend(table)
            points.extend(dict(batch=i, **r) for r in scan(w, full=False))
            print(summary, flush=True)
    print("training seconds incl checks", time.monotonic() - start)
    np.save(out / "actor.npy", w)
    for name, rows in [
        ("updates", logs),
        ("screen", checks),
        ("dev", dev),
        ("trim_history", points),
        ("trim", scan(w)),
    ]:
        write(out / (name + ".tsv"), rows)
    write(
        out / "coverage.tsv",
        [
            {
                "worker": j,
                "height": s["height"],
                "mode": s["mode"],
                "task": name,
                "episodes": episodes[j, q],
                "frames": frames[j, q],
            }
            for j, s in enumerate(specs)
            for q, name in enumerate(TASKS)
        ],
    )
    for park in (False, True):
        scores = [row for h in (False, True) for row in stationary(w, h, park, out, evaluate=evaluate)]
        write(out / ("park.tsv" if park else "stand.tsv"), scores)
    print(
        "steps",
        count * N * T,
        "minimum task count",
        episodes.min(),
        "long completed",
        sum(l["long_complete"] for l in logs),
    )


if __name__ == "__main__":
    train(
        Path(sys.argv[1]),
        int(sys.argv[2]),
        int(sys.argv[3]),
        Path(sys.argv[4]) if len(sys.argv) > 4 else None,
    )
