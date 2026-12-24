"""逐个复测整局策略，核对纵横向合用时能否保住原来的得分。"""

from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import sys
import numpy as np
from v76s_probe import one
from v76t import extend
from v761_eval import make_plan, write
from v761b_eval import roads


def combined(x, y):
    v = extend(x)
    v[-13:] = extend(y)[-13:]
    return v


def main(d):
    def load(name):
        return np.load(d / name / "actor.npy")

    candidates = {
        n: load(n) for n in ("episode", "edge", "mixed", "tx", "tx2", "ty", "ty2")
    }
    for name in ["episode", "mixed", "road", "tx", "tx2"]:
        candidates[name + "-ty"] = combined(load(name), load("ty"))
    w = candidates["road-ty"]
    out = d / "compare"
    out.mkdir()
    np.save(out / "actor.npy", w)
    cases = [
        (n, s)
        for n, s, _ in make_plan()
        if s.get("profile")
        and (
            (n.startswith("brake/") and s["speed"] in (1.6, 3.0))
            or (
                n.startswith("M3/")
                and s["speed"] == 3
                and (s["profile"] == "level" or s["height"] == 830)
            )
        )
    ]
    with ThreadPoolExecutor(12) as pool:
        rows = list(
            pool.map(
                one,
                [
                    (key, w, n, s)
                    for key, w in candidates.items()
                    for n, s in roads() + cases
                ],
            )
        )
    write(out / "scores.tsv", rows)
    summary = []
    for key in candidates:
        r = [z for z in rows if z["arm"] == key]
        f = [z for z in r if z["name"].startswith("M3/") and z["profile"] == "level"]
        summary.append(
            dict(
                arm=key,
                roads=sum(z["passed"] for z in r[:48]),
                complete=sum(z["end"] == "time" for z in r[:48]),
                flat=sum(z["passed"] for z in r[48:]),
                fast=np.mean([z["speed"] for z in f]),
                launch=np.mean([z["launch"] for z in f]),
                **{f"push{k}": r[k]["speed"] for k in (9, 21, 33, 45)},
            )
        )
    write(out / "summary.tsv", summary)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
