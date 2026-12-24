"""复测全部得失变化场次与纵推，比较原速及上下 0.02、0.05 m/s。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from e6 import read, write, check
from v761b_eval import measure, roads
from v76s_final import BASE, load_base


def run(source, out):
    ref = {(r["half"], r["profile"], r["id"]): r for r in read(source / "roads.tsv")}
    previous = load_base()
    models = [("1b", np.load(BASE)), ("trial", np.load(source / "actor.npy"))]
    ids = {
        k[-1]
        for k, r in ref.items()
        if r["passed"] != previous[k]["passed"] or r["axis"] == "x"
    }
    jobs = []
    for n, s in roads():
        if n in ids:
            for h in [False, True]:
                for p in ["level", "follow"]:
                    for delta in [-0.05, -0.02, 0, 0.02, 0.05]:
                        for label, w in models:
                            jobs.append(
                                (
                                    None,
                                    label,
                                    w,
                                    h,
                                    p,
                                    n,
                                    dict(s, speed=s["speed"] + delta),
                                )
                            )
    with ThreadPoolExecutor(12) as pool:
        rows = list(pool.map(measure, jobs))
    v0 = {n: s["speed"] for n, s in roads()}
    for r in rows:
        r["dv"] = round(r["v_ref"] - v0[r["id"]], 3)
        if r["dv"] == 0:
            old = (ref if r["arm"] == "trial" else previous)[
                str(r["half"]), r["profile"], r["id"]
            ]
            for k in ("end", "passed", "issues", "seconds", "lean", "max_y"):
                check(str(r[k]) == old[k], (r["arm"], r["id"], k))
    write(out, rows)
    for n in sorted(ids):
        data = [r for r in rows if r["id"] == n]
        print(
            n,
            *(sum(r["passed"] for r in data if r["arm"] == a) for a, _ in models),
            min(
                r["speed"]
                for r in data
                if r["arm"] == "trial" and r["speed"] is not None
            ),
        )


if __name__ == "__main__":
    run(Path(sys.argv[1]), Path(sys.argv[2]))
