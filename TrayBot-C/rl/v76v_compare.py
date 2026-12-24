"""匹配同一起点的整局训练分支，先在原开发表检查是否发生干扰。"""

import sys
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from e6 import write, check
from v76s_probe import one
from v761b_eval import roads
import v76v
import v76w


def merge(x, y):
    expand = v76w.expand if x.size == 67768 and x[-27] == 3 else v76v.expand
    a = expand(x)
    b = expand(y)
    np.testing.assert_array_equal(a[:-26], b[:-26])
    a[-13:] = b[-13:]
    return a


def screen(out, candidates, profiles=("level", "follow")):
    out.mkdir()
    table = []
    jobs = [
        (k, w, n, dict(s, profile=p))
        for k, w in candidates.items()
        for p in profiles
        for n, s in roads()
    ]
    with ThreadPoolExecutor(12) as pool:
        rows = list(pool.map(one, jobs))
    write(out / "scores.tsv", rows)
    for arm, w in candidates.items():
        np.save(out / (arm + ".npy"), w)
        for profile in profiles:
            r = [x for x in rows if x["arm"] == arm and x["profile"] == profile]
            p = [
                x
                for x, (_, s) in zip(r, roads(), strict=True)
                if s.get("challenge", {}).get("push_x_Ns")
            ]
            check(len(p) == 4, "missing push")
            passed = [x for x in r if x["passed"]]
            table.append(
                dict(
                    arm=arm,
                    profile=profile,
                    passed=len(passed),
                    complete=sum(x["end"] == "time" for x in r),
                    mean_speed=np.mean([x["speed"] for x in passed])
                    if passed
                    else None,
                    best_push=min(
                        (x["speed"] for x in p if x["speed"] is not None), default=None
                    ),
                    push=sum(x["passed"] for x in p),
                    losses="|".join(x["name"] for x in r if not x["passed"]),
                )
            )
    write(out / "summary.tsv", table)


if __name__ == "__main__":
    x, y, d = map(Path, sys.argv[1:])
    w = merge(np.load(x), np.load(y))
    screen(d, {"combined": w})
