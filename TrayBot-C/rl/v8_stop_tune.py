"""停车微调。换场才存完整状态，回归阶段永远关探索。"""

import argparse
import json
import time
from pathlib import Path

import numpy as np
from v8_stop import restore
from v8_stop_check import check, unsafe
from v8_stop_train import (
    SIZE,
    WARM,
    FineTune,
    Sampler,
    collect,
    init,
    plan,
    sac,
    save,
    snapshot,
)
from v76pure_sample import CHASSIS

clock = time.monotonic


def plateau(rows):
    panels = [r for r in rows if "park" in r and r["batch"] % 250 == 0]
    if len(panels) < 3:
        return False
    if all(not r["eligible"] for r in panels[-3:]):
        return True
    # An alert removed, another vehicle stopped, or 10% off the long tail
    # justifies another three panels of patience.
    last = 0
    score = (999, 999, 1e9)
    for i, r in enumerate(panels):
        if not r["eligible"]:
            continue
        current = (
            r["near_alerts"],
            -min(r["uphill_locked"], r["downhill_locked"]),
            max(r["uphill_p90_mm"], r["downhill_p90_mm"]),
        )
        if current[:2] < score[:2] or (current[:2] == score[:2] and current[2] < score[2] * 0.90):
            last = i
            score = current
    return len(panels) - 1 - last >= 3


def tune(folder, limit, smoke=False):
    folder = folder.resolve()
    out = folder / ("smoke" if smoke else "tune")
    out.mkdir(exist_ok=True)
    init(1)
    rng = np.random.default_rng()
    net = FineTune()
    prior = out / "latest.pt"
    replay, ema, meta = restore(prior if prior.exists() else folder / "ready.pt", net, rng)
    start = meta["start"]
    base = ema[:CHASSIS].copy()
    if prior.exists() and (out / "stop.json").exists():
        stopped = json.loads((out / "stop.json").read_text())
        if stopped["reason"] != "budget":
            raise RuntimeError("safety or plateau stop is final for this branch")
    first = meta["batch"] if meta["phase"] == "tune" else 0
    reports = meta.get("reports", [])
    log = meta.get("log", [])
    best = meta.get("best")
    if not (first < limit <= (1500 if start == 8050 else 500) and limit % 50 == 0):
        raise ValueError("budget must end at a new 50-batch boundary")
    for i in range(first + 1, limit + 1):
        if i % 50 == 1:
            specs = plan(start, (WARM + i - 1) // 50)
            pool = Sampler(specs)
            (out / f"bank-{i:04d}.json").write_text(json.dumps(specs))
        t = clock()
        data, row = collect(pool, net, rng, WARM + i)
        replay.add(data)
        sampled = clock()
        stats = net.update(replay, i, 48, SIZE)
        learned = clock()
        raw = net.actor.export()
        if not np.isfinite(raw).all() or stats["q_abs_max"] > 1000:
            raise FloatingPointError("unsafe SAC result")
        if not np.array_equal(raw[: len(base)], base):
            raise AssertionError("chassis backbone changed")
        ema += (raw - ema) * sac.EMA
        row.update(
            stats,
            step=i,
            sample_s=sampled - t,
            learn_s=learned - sampled,
            norm=float(np.linalg.norm(ema[len(base) : -1])),
            lr=net.lr[0].item(),
        )
        log.append(row)
        if i % 50:
            continue
        dest = out / f"{i:05d}"
        dest.mkdir()
        np.save(dest / "ema.npy", ema)
        np.save(dest / "raw.npy", raw)
        save(out / "updates.tsv.gz", log)
        full = i % 250 == 0
        danger = False
        improved = False
        if full or i <= 500 or smoke:
            t = clock()
            report = check(dest, ema, i, full or i == 50 or smoke)
            report.update(seconds=clock() - t)
            reports.append(report)
            save(out / "reports.tsv", reports)
            print(json.dumps(report), flush=True)
            danger = unsafe(report)
            if (full or i == 50) and report["eligible"]:
                key = (
                    report["near_alerts"],
                    -min(report["uphill_locked"], report["downhill_locked"]),
                    max(report["uphill_p90_mm"], report["downhill_p90_mm"]),
                    -report["road"],
                )
                if best is None or key < tuple(best[:-1]):
                    best = (*key, i)
                    improved = True
        snapshot(
            prior,
            net,
            replay,
            ema,
            rng,
            "tune",
            i,
            start=start,
            reports=reports,
            log=log,
            best=best,
        )
        if improved:
            import os

            tmp = out / "candidate.tmp"
            tmp.unlink(missing_ok=True)
            os.link(prior, tmp)
            tmp.replace(out / "candidate.pt")
        reason = (
            "alarm"
            if danger
            else ("plateau" if plateau(reports) else "budget" if i == limit else "")
        )
        if reason:
            (out / "stop.json").write_text(json.dumps({"step": i, "reason": reason, "best": best}))
            return


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    p.add_argument("--limit", type=int, required=True)
    p.add_argument("--smoke", action="store_true")
    args = p.parse_args()
    tune(args.folder, args.limit, args.smoke)
