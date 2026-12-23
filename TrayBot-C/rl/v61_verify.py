"""复核已发布的策略和开发工况。已揭晓留出只核对摘要、清单和逐场表。"""

from pathlib import Path
import sys
import gzip
import csv
from e6 import REF, check, read, FIELDS
from e6_run import standard
from v6_eval import models
from v6_pool import cases
from v61 import run
from v61_dev import DEV
from v61_eval import get_plan


def table(path):
    with gzip.open(path, "rt") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def verify(root):
    info = root / "eval/freeze"
    policies = list(models(info))
    names = {m[0] for m in policies}
    check(names == {"mpc21", "pd50", "pd100", "episode50", "episode100", "rl50", "rl100"}, "模型清单")
    rows = read(root / "spread/dev.tsv")
    scores = {(r["arm"], r["seed"], r["half"], r["id"]): r for r in rows}
    check(len(scores) == len(rows) == 768, "开发场次")
    for arm, hz, w in policies:
        if not arm.startswith("rl"):
            continue
        seed = next(
            r["file"].split("-")[1].split(".")[0] for r in read(info / "frozen.tsv") if r["arm"] == arm
        )
        for half in (False, True):
            plan = [dict(c, spec=dict(c["spec"], half=half)) for c in cases(DEV, 12)]
            for r in run(plan, hz, w).rows:
                prior = scores[arm, seed, str(half), r["id"]]
                for k in FIELDS:
                    check(prior[k] == ("" if r[k] is None else str(r[k])), (arm, r["id"], k))
    print("双频、双步长开发场次逐字段一致，48 场")
    data = root / "eval"
    halves = set()
    for suite in ("public", "blind", "special", "half"):
        if suite == "half":
            ids = halves
        else:
            plan = get_plan(data, suite)
            ids = {c["id"] for c in plan}
            check(len(plan) == len(ids), suite)
        expected = {(i, a) for i in ids for a in names}
        for t in ("full", "shared", "impact"):
            rows = table(data / f"{suite}-{t}.tsv.gz")
            check(
                len(rows) == len(expected) and {(r["id"], r["arm"]) for r in rows} == expected, (suite, t)
            )
            if t == "full":
                if suite == "public":
                    halves = {c["id"] for c in plan if standard(c)} | {
                        r["id"] for r in rows if int(r["vs_mpc"])
                    }
                for g in read(data / f"{suite}-groups.tsv"):
                    if g["family"] != "all":
                        continue
                    matched = [
                        r for r in rows if r["arm"] == g["arm"] and r["id"].split("/")[0] == g["tier"]
                    ]
                    check(
                        (
                            len(matched),
                            sum(r["passed"] == "True" for r in matched),
                            sum(r["end"] != "time" for r in matched),
                        )
                        == tuple(int(g[k]) for k in ("n", "passed", "early")),
                        g,
                    )
        print(suite, len(expected))
    drives = table(data / "drive.tsv.gz")
    check(len({(r["case"], r["arm"], r["half"]) for r in drives}) == len(drives) == 518, "驾驶对照")
    print("驾驶", len(drives))


if __name__ == "__main__":
    verify(Path(sys.argv[1]) if len(sys.argv) > 1 else REF / "rl-v61")
