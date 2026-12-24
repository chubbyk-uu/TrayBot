"""1c 固定球复测。固定对照和共同通过均值同时保留。"""

import argparse
import csv
import gzip
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, read, write
from v761_eval import make_plan, simulate
from v761b_edges import run as edges
from v761b_eval import paired, roads
from v761b_push import run as pushes
from v761c import BASE

OPTIONS = {"baseline": BASE, "labels": ("1b", "1c")}


def speed_probes(w):
    plan = [
        (n, s)
        for n, s, _ in make_plan()
        if n.startswith("M3/") and s.get("speed") == 3 and s["profile"] == "level"
    ]
    plan += [
        (n, dict(s, challenge={}))
        for n, s in roads()
        if "push_x_Ns" in s.get("challenge", {})
    ]
    check(len(plan) == 14, "speed probes")

    def one(job):
        name, s = job
        m, x = simulate(w, s)
        check(m["end"] == "time", f"speed probe ended early: {name}")
        v = x[:, 6] - s["speed"]
        return {
            "id": name,
            "mae": m["speed_mae"],
            "signed": v[4499:5799].mean(),
            "late": v[5199:5799].mean(),
            "cruise": v[9499:10999].mean(),
            "ref": x[4499, 8],
            "speed": s["speed"],
        }

    with ThreadPoolExecutor(6) as pool:
        return list(pool.map(one, plan))


def archive(name):
    with gzip.open(BASE.parent / name, "rt") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def group(rows, arm, h, p):
    return {
        r["id"]: r
        for r in rows
        if r["arm"] == arm
        and r["half"] == h
        and r["profile"] == p
        and r["id"].count("/") == 1
    }


def hit(g):
    return {n for n, r in g.items() if r["passed"] == "True"}


def mean(rows, key="speed"):
    values = [r[key] for r in rows]
    if not values or any(v == "" for v in values):
        return None
    return float(np.mean(list(map(float, values))))


def report(out, gate):
    rows = read(out / "roads.tsv")
    old = archive("roads.tsv.gz")
    flat = read(gate / "scores.tsv")
    flat_old = archive("scores.tsv.gz")
    profiles = [(h, p) for h in ("False", "True") for p in ("level", "follow")]
    fixed = set.intersection(*(hit(group(old, "1b", h, p)) for h, p in profiles))
    check(len(fixed) == 28, "1b fixed panel")
    results = []
    for h, p in profiles:
        base = group(rows, "1b", h, p)
        original = group(old, "1b", h, p)
        trial = group(rows, "1c", h, p)
        check(
            len(trial) == 48 and trial.keys() == base.keys() == original.keys(),
            "48 roads",
        )
        for n, b in base.items():
            check(
                all(
                    b[k] == original[n][k]
                    for k in ("passed", "end", "speed", "yaw", "stop", "max_y")
                ),
                n,
            )
        shared = hit(base) & hit(trial)
        for arm, g, records in [("1b", base, flat_old), ("1c", trial, flat)]:
            fast = [
                r
                for r in records
                if r["half"] == h
                and r["profile"] == "level"
                and r["arm"] == "park"
                and r["group"] == "M3"
                and float(r["target"]) == 3
            ]
            check(len(fast) == 10, "3 m/s M3")
            forced = [r for r in g.values() if r["axis"] == "x"]
            clean = [
                r
                for r in rows
                if r["arm"] == arm
                and r["half"] == h
                and r["id"].endswith("/none")
                and r["id"].rsplit("/", 1)[0] in {z["id"] for z in forced}
            ]
            check(len(clean) == len(forced) == 4, "longitudinal cases")
            results.append(
                {
                    "arm": arm,
                    "half": h,
                    "profile": p,
                    "passed": len(hit(g)),
                    "complete": sum(r["end"] == "time" for r in g.values()),
                    "push": sum(r["passed"] == "True" for r in forced),
                    "push_speed": mean(forced),
                    "fast_level": mean(fast),
                    "clean_level": mean(clean),
                    "shared": len(shared),
                    "speed": mean([g[k] for k in sorted(shared)]),
                    "yaw": mean([g[k] for k in sorted(shared)], "yaw"),
                    "fixed_pass": len(hit(g) & fixed),
                    "new_early": "|".join(
                        n
                        for n, r in g.items()
                        if r["end"] != "time" and base[n]["end"] == "time"
                    ),
                    "fixed_speed": mean([g[k] for k in sorted(fixed)]),
                }
            )
    write(out / "compare.tsv", results)


def checkpoints(directory):
    fast_ids = {
        n for n, s, _ in make_plan() if n.startswith("M3/") and s.get("speed") == 3
    }
    baseline = None
    panel = None
    rows = []
    for i in [50, 500, 1000, 1500, 2000]:
        flat = read(directory / f"flat-{i}.tsv")
        road = {r["id"]: r for r in read(directory / f"roads-{i}.tsv")}
        fast = [r for r in flat if r["id"] in fast_ids]
        check(len(fast) == 10 and len(road) == 48, "incomplete checkpoint")
        if baseline is None:
            baseline = road
            panel = hit(baseline)
        both = hit(road) & panel
        rows.append(
            {
                "batch": i,
                "fast": mean(fast),
                "shared": len(both),
                "base_speed": mean([baseline[k] for k in sorted(both)]),
                "speed": mean([road[k] for k in sorted(both)]),
                "fixed_pass": len(hit(road) & panel),
                "fixed_speed": mean([road[k] for k in sorted(panel)]),
                "early_on_panel": sum(road[k]["end"] != "time" for k in panel),
            }
        )
    write(directory.parent / "review/tracking.tsv", rows)


def historical(out):
    old = read(BASE.parents[2] / "rl-v75d/roads/scores.tsv")
    road = read(out / "roads.tsv")
    rows = []
    for h in ("False", "True"):
        d = {r["id"]: r for r in old if r["arm"] == "park" and r["half"] == h}
        b = group(road, "1b", h, "level")
        c = group(road, "1c", h, "level")
        panel = hit(d) & hit(b)
        check(len(panel) == 29, "1b & V7.5-D shared roads")
        for k in sorted(panel):
            rows.append(
                {
                    "half": h,
                    "id": k,
                    "free_d": d[k]["speed"],
                    "fixed_b": b[k]["speed"],
                    "fixed_c": c[k]["speed"],
                    "end_c": c[k]["end"],
                    "passed_c": c[k]["passed"],
                }
            )
    write(out / "historical.tsv", rows)


def main(gate, out):
    paired(gate, out, **OPTIONS)
    report(out, gate)
    historical(out)
    pushes(gate / "actor.npy", out / "push.tsv", **OPTIONS)
    edges(out, gate, **OPTIONS, include_base=True)
    write(out / "speed.tsv", speed_probes(np.load(gate / "actor.npy")))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("gate", type=Path)
    cli.add_argument("out", type=Path)
    args = cli.parse_args()
    main(args.gate, args.out)
