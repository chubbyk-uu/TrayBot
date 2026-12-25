"""固定球纯 PPO 关探索复测。训练入口与复测均采用整形航向。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from itertools import product
from pathlib import Path

import numpy as np
from v761b_eval import measure, roads, scenarios
from v76pure_eval import save
from v76pure_sample import CHASSIS, Sampler, metrics, native
from v76y_eval import HEIGHTS, MODES, RATES, steer


def slopes(w):
    """Hold the same stop for 24 extra seconds. Report actual occupancy of the incline."""
    rows = []
    for half, deck, grade in product((False, True), ("level", "follow"), (6, 12)):
        specs = [
            dict(group="single", task="slope_stop", height=h, mode=mode, seed=1680000000+i,
                 speed=1.2, seconds=40, fixed=True, kind=kind, tilt=0., half=half, challenge={},
                 deck=deck, follow=float(deck == "follow"), grade=grade, start=7.8, length=3.6)
            for i, (h, mode, kind) in enumerate(product(HEIGHTS, MODES, ("uphill", "downhill")))
        ]
        pool = Sampler(specs)
        m = metrics(np.concatenate([pool.collect(w, count=500) for _ in range(4)], axis=1))
        for i, spec in enumerate(specs):
            valid = m["episode"][i] == 0
            n = int(valid.sum())
            stop = slice(800, n)
            x, y = m["x"][i], m["y"][i]
            zone = (m["left"][i] > 0) & (m["right"][i] > 0)
            assert m["end"][i, n-1] > 0
            rows.append(dict(
                **{k: spec[k] for k in ("half", "deck", "grade", "kind", "height", "mode", "seed")},
                end=native.reasons[int(m["end"][i, n-1])], steps=n,
                x16=x[799] if n >= 800 else None, x_end=x[n-1],
                reached=int(zone[:n].any()), exited=int(m["rear"][i,:n].any()),
                on_slope16=int(n >= 800 and zone[799]),
                slope_steps=int(zone[stop].sum()),
                stop16=float(abs(m["v"][i,750:800]).mean()) if n >= 800 else None,
                distance_mm=1000*np.hypot(x[n-1]-x[799], y[n-1]-y[799]) if n > 800 else None,
                yaw_mae=abs(m["yaw"][i,stop]).mean() if n > 800 else None,
                slip_rms=np.sqrt((m["slip"][i,stop]**2).mean()) if n > 800 else None,
            ))
    return rows


def run(source, out, mode, workers):
    out.mkdir()
    w = np.load(source)
    if w.shape != (CHASSIS,) or w.dtype != np.float32 or not np.isfinite(w).all():
        raise ValueError("raw chassis network required")
    monitor = mode == "monitor"
    with ThreadPoolExecutor(workers) as pool:
        if mode == "extras":
            turns = product([w], [False, True], [-1.9, 1.9],
                            [s*r for r in RATES for s in (-1, 1)], HEIGHTS, MODES, [True, False])
            rows = list(pool.map(partial(steer, pure=True), turns))
            assert len(rows) == 960
            save(out / "turns.tsv", rows)
            save(out / "slopes.tsv", slopes(w))
            return
        cases = roads() if monitor else list(scenarios())
        jobs = [(out if not monitor and n.count("/") == 1 else None, source.stem,
                 w, half, profile, n, dict(s, pure=True))
                for half in ((False,) if monitor else (False, True))
                for profile in ("level", "follow") for n, s in cases
                if profile == "level" or n.count("/") == 1]
        rows = list(pool.map(measure, jobs))
    assert len(rows) == (96 if monitor else 296)
    save(out / "roads.tsv", rows)
    summary = []
    for half in ((False,) if monitor else (False, True)):
        for profile in ("level", "follow"):
            g = {r["id"]: r for r in rows if r["half"] == half and r["profile"] == profile}
            main = [r for name, r in g.items() if name.count("/") == 1]
            pushes = [r for r in main if r["axis"] == "x"]
            assert len(main) == 48 and len(pushes) == 4
            if not monitor and profile == "level":
                for r in main:
                    if r["axis"]:
                        sign = ("plus", "minus") if r["axis"] == "x" else ("left", "right")
                        dup = g[r["id"] + "/" + sign[int(r["push"] < 0)]]
                        assert all(r[k] == dup[k] for k in ("end", "speed", "yaw", "lean", "stop"))
            passed = sum(r["passed"] for r in main)
            complete = sum(r["end"] == "time" for r in main)
            summary.append(dict(half=half, profile=profile, passed=passed, complete=complete,
                                push=sum(r["passed"] for r in pushes),
                                road_ok=passed >= 31 and complete >= 40))
    save(out / "summary.tsv", summary)
    print(summary)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--mode", choices=("monitor", "roads", "extras"), default="roads")
    cli.add_argument("--workers", type=int, default=16)
    args = cli.parse_args()
    run(args.source, args.out, args.mode, args.workers)
