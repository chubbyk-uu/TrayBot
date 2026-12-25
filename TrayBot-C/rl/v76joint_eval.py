"""关探索独立复测。按真实事件切片，只做诊断，不送回训练或改正式分数。"""
import argparse
import contextlib
import io
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np
from v761_eval import MODES, simulate
from v761b_eval import roads
from v76joint_course import BANKS
from v76pure_eval import save
from v76pure_report import read
from v76pure_road import run

LAST = BANKS * 50
CHECKS = (*range(500, LAST, 500), LAST)


def slopes():
    for j, (h, m, v, grade) in enumerate(product(range(630, 1031, 100), MODES,
                                               (1.25, 1.55), (6, 10, 13, 16))):
        yield f"long/{j:03d}", dict(kind="uphill", height=h, mode=m, speed=v, grade=grade,
                                     seed=1685620000+j, length=8., start=2*v)


def event(row, x, spec, half):
    """The returned timestamp is the zero-based sample index in milliseconds."""
    k = 1 + int(half)
    v = spec["speed"]
    slope = spec["kind"] in ("route", "uphill", "downhill")
    approach = x[:, 10] >= spec.get("start", min(6., 2*v))
    loss = (x[:, 29:31].min(1) < 1) & (np.arange(len(x)) > 3500*k)
    t = np.flatnonzero(approach if slope else loss)
    row.update(category="grade" if slope else "impact", grade=spec.get("grade"),
               reached=bool(approach.any()), event_ms=None, speed0=None, speed1=None,
               speed2=None, heading400=None, lateral1500=None)
    if not len(t):
        return
    i = t[0]
    row["event_ms"] = i/k
    for j, (a, b) in enumerate(((0, 400), (400, 1200), (1200, 1600))):
        if len(x) >= i+b*k:
            row[f"speed{j}"] = np.abs(x[i+a*k:i+b*k, 6] - v).mean()
    if len(x) >= i+400*k:
        row["heading400"] = abs(x[i:i+400*k, 7].sum()) / (1000*k)
    if len(x) >= i+1500*k:
        row["lateral1500"] = abs(x[i+1500*k-1, 11]-x[i, 11])


def diagnostics(weights, workers=6, grid=False, half=False):
    def test(case):
        name, s = case
        m, x = simulate(weights, dict(s, pure=True, audit=True, profile="level", half=half))
        row = dict(id=name, seed=s["seed"], half=half, end=m["end"], passed=m["pass"],
                   speed=m["speed_mae"], seconds=m["duration_s"])
        event(row, x, s, half)
        return row

    cases = slopes() if grid else [(n, s) for n, s in roads()
        if s["kind"] in ("uphill", "downhill", "route", "groove", "step", "pit")]
    with ThreadPoolExecutor(workers) as pool:
        return list(pool.map(test, cases))


def monitor(path, out, workers):
    with contextlib.redirect_stdout(io.StringIO()):
        run(path, out, "monitor", workers)
    scores = {r["id"]: r for r in read(out / "roads.tsv") if r["profile"] == "level"}
    events = diagnostics(np.load(path), workers)
    for row in events:
        raw = scores[row["id"]]
        assert (raw["end"], raw["passed"]) == (row["end"], str(row["passed"]))
        assert (float(raw["speed"]) if raw["speed"] else None) == row["speed"]
    save(out / "events.tsv", events)
    return [(r["profile"], int(r["passed"]), int(r["complete"])) for r in read(out / "summary.tsv")]


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("path", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--workers", type=int, default=6)
    cli.add_argument("--grid", action="store_true")
    a = cli.parse_args()
    if a.grid:
        save(a.out, diagnostics(np.load(a.path), a.workers, grid=True))
    else:
        print(monitor(a.path, a.out, a.workers))
