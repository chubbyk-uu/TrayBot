"""在固定的开发指令上比较碰框、完赛和峰值。选出的候选还必须做全量回归。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from v8_archive import read, save
from v8_pad import REF, compare
from v8_stop import parent
from v8_tray_eval import check as review
from v8_turns import check
from v76tray_eval import cases

BASE = "ema-1700"


def delta(rows, ref):
    def finishes(data):
        return {int(r["seed"]) for r in data if r["end"] == "time"}

    before, after = finishes(ref), finishes(rows)
    if (
        len(rows) != 24
        or len(ref) != 24
        or {int(r["seed"]) for r in rows} != {int(r["seed"]) for r in ref}
    ):
        raise ValueError("missing or unpaired turn")
    return {
        "complete": len(after),
        "gained": len(after - before),
        "lost": len(before - after),
        "rim": sum(s["end"] == "rim" for s in rows),
        "tilt": sum(s["end"] == "tilt" for s in rows),
        "within": sum(s["end"] == "time" and float(s["peak_mm"]) <= 100 for s in rows),
    }


def probe(path, out):
    initial = read(REF / "pad/turns-full.tsv.gz")
    tray = np.load(path)
    arena = next(c for c in cases() if c[0] == "manual/pad-arena")
    jobs = [(path.stem, parent(8050), tray, arena, h) for h in (False, True)]
    with ThreadPoolExecutor(2) as pool:
        pairs = list(pool.map(compare, jobs))
    details = []
    summary = []
    for h, run in enumerate(pairs):
        rows = check(tray, bool(h))
        ref = [r for r in initial if r["arm"] == BASE and r["half"] == str(bool(h))]
        details.extend(rows)
        summary.append(
            dict(arm=path.stem, half=bool(h), end=run["end"], peak=run["peak"], **delta(rows, ref))
        )
    folder = out / path.stem
    folder.mkdir()
    save(folder / "pairs.tsv", pairs)
    save(folder / "turns.tsv", details)
    save(folder / "summary.tsv", summary)
    return summary


def ranking(s):
    return (
        all(r["end"] == "time" and int(r["lost"]) == 0 for r in s),
        sum(int(r["complete"]) for r in s),
        -max(float(r["peak"]) for r in s),
    )


def analyze(paths, out):
    records = []
    for path in paths:
        rows = probe(path, out)
        records.append((path, rows))
    save(out / "screen.tsv", [r for _, rows in records for r in rows])
    best, summary = max(records, key=lambda item: ranking(item[1]))
    print(best.stem, ranking(summary), flush=True)
    for path in dict.fromkeys((best, paths[-1])):
        for half in [False, True]:
            r = review(parent(8050), np.load(path), half, out / path.stem / str(int(half)))
            print(
                path.stem,
                half,
                r["basic_ok"],
                r["road"],
                r["road_complete"],
                r["fixed_rms"],
                r["sport"],
                r["sport_complete"],
                flush=True,
            )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("weights", type=Path, nargs="+")
    args = p.parse_args()
    args.out.mkdir()
    analyze(args.weights, args.out)
