"""复跑固定球底盘原平地表、道路及受推，保留两档步长和相对 1b 的得失。"""

import argparse
import csv
import gzip
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, read, write
from v761_eval import PROFILES, evaluate, make_plan
from v761b_eval import measure, roads
from v761b_push import run as pushes
from v761c import BASE
from v761c_speed import run as speeds


def table(p, rows):
    write(p, rows, list(dict.fromkeys(k for r in rows for k in r)))


def load_base():
    with gzip.open(BASE.parent / "roads.tsv.gz", "rt") as f:
        return {
            (r["half"], r["profile"], r["id"]): r
            for r in csv.DictReader(f, delimiter="\t")
            if r["arm"] == "1b" and r["id"].count("/") == 1
        }


def compare(out, weights):
    out.mkdir()
    w = np.load(weights)
    np.save(out / "actor.npy", w)
    plan = roads()
    check(len(plan) == 48, "roads")
    base = load_base()
    profiles = ["level", "follow"]
    with ThreadPoolExecutor(16) as pool:
        rows = list(
            pool.map(
                measure,
                [
                    (out, "trial", w, h, p, n, s)
                    for h in [False, True]
                    for p in profiles
                    for n, s in plan
                ],
            )
        )
    table(out / "roads.tsv", rows)
    summary = []
    for h in (False, True):
        for p in profiles:
            group = {r["id"]: r for r in rows if r["half"] == h and r["profile"] == p}
            old = {n: base[str(h), p, n] for n in group}
            both = [
                n
                for n, r in group.items()
                if r["passed"] and old[n]["passed"] == "True"
            ]
            push = [r for r in group.values() if r["axis"] == "x"]
            check(len(group) == 48 and len(push) == 4, "incomplete")
            summary.append(
                dict(
                    half=h,
                    profile=p,
                    passed=sum(r["passed"] for r in group.values()),
                    complete=sum(r["end"] == "time" for r in group.values()),
                    rescued="|".join(
                        n
                        for n, r in group.items()
                        if r["passed"] and old[n]["passed"] != "True"
                    ),
                    lost="|".join(
                        n
                        for n, r in group.items()
                        if not r["passed"] and old[n]["passed"] == "True"
                    ),
                    both=len(both),
                    **{
                        tag + k: np.mean([float(t[n][k]) for n in both])
                        if both
                        else None
                        for tag, t in (("base_", old), ("", group))
                        for k in ("speed", "yaw", "stop")
                    },
                    push_pass=sum(r["passed"] for r in push),
                    best_push=min(r["speed"] for r in push if r["speed"] is not None),
                )
            )
    write(out / "summary.tsv", summary)
    pushes(weights, out / "push.tsv", baseline=BASE, labels=("1b", "trial"))


def flat(out, weights):
    out.mkdir(exist_ok=True)
    w = np.load(weights)
    plan = make_plan()
    with ThreadPoolExecutor(16) as pool:
        rows = list(
            pool.map(
                evaluate, [(out, "trial", w, h, c) for h in [False, True] for c in plan]
            )
        )
    check(len(rows) == 656, "flat cases")
    table(out / "flat.tsv", rows)
    speeds(weights, out / "fast.tsv", candidate="trial")
    fast = read(out / "fast.tsv")
    metrics = []
    for h in (False, True):
        a = [r for r in rows if r["half"] == h]
        counts = {
            p: sum(
                r["passed"]
                for r in a
                if r["group"] in ("M3", "brake", "slalom") and r["profile"] == p
            )
            for p in PROFILES
        }
        counts.update(
            {
                k: sum(r["passed"] for r in a if r["group"] == k)
                for k in (
                    "park",
                    "restart",
                    "push",
                    "standard",
                    "sport",
                    "pad",
                    "pad-arena",
                )
            }
        )
        for k in ("launch", "score", "total"):
            for arm in ("1b", "trial"):
                data = [
                    float(r[k]) for r in fast if r["half"] == str(h) and r["arm"] == arm
                ]
                check(len(data) == 10, "fast cases")
                counts[arm + "_" + k] = np.mean(data)
        counts["max_mm"] = max(r["net_mm"] for r in a if r["group"] == "park")
        counts["advance"] = (
            all(counts[p] == 69 for p in PROFILES)
            and all(
                counts[k] == n
                for k, n in [
                    ("park", 18),
                    ("restart", 6),
                    ("push", 2),
                    ("standard", 20),
                ]
            )
            and counts["trial_score"] <= 0.020
            and all(
                counts["trial_" + k] < counts["1b_" + k] for k in ("launch", "total")
            )
        )
        metrics.append(dict(half=h, **counts))
    write(out / "decision.tsv", metrics)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("weights", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--flat", action="store_true")
    args = cli.parse_args()
    if args.flat:
        flat(args.out, args.weights)
    else:
        compare(args.out, args.weights)
