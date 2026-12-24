"""复查步长或盘面动作改变判定的临界路段，原考核结果不动。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, read, write
from v761b_eval import BASE, measure, roads


def run(source, out, *, baseline=BASE, labels=("1a", "1b"), include_base=False):
    ref = {
        (r["arm"], r["half"], r["profile"], r["id"]): r
        for r in read(source / "roads.tsv")
        if r["id"].count("/") == 1
    }
    jobs = []
    models = [(labels[0], np.load(baseline)), (labels[1], np.load(out / "actor.npy"))]
    for name, spec in roads():
        results = {
            row["passed"]
            for (a, _, _, n), row in ref.items()
            if (a == labels[1] or (include_base and a == labels[0])) and n == name
        }
        if len(results) < 2:
            continue
        for arm, w in models:
            for half in (False, True):
                for profile in ("level", "follow"):
                    for dv in (-0.05, -0.02, 0.0, 0.02, 0.05):
                        s = dict(spec, speed=spec["speed"] + dv)
                        jobs.append((None, arm, w, half, profile, name, s))
    speeds = {name: s["speed"] for name, s in roads()}
    with ThreadPoolExecutor(12) as p:
        rows = list(p.map(measure, jobs))
    for r in rows:
        r["dv"] = round(r["v_ref"] - speeds[r["id"]], 3)
        if r["dv"] == 0:
            original = ref[r["arm"], str(r["half"]), r["profile"], r["id"]]
            for k in ("passed", "end", "issues", "seconds", "lean", "max_y"):
                check(str(r[k]) == original[k], (k, r["id"]))
    if rows:
        write(source / "edges.tsv", rows)
    print(len(rows), "adjacent speed trials")


if __name__ == "__main__":
    run(Path(sys.argv[1]), Path(sys.argv[2]))
