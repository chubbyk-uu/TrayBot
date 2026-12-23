"""只读复核 V7 的权重、一次性留出清单、逐场判定和分层统计。"""

import csv
import gzip
import json
from itertools import product

from e6 import REF, check, digest, read
from e6_run import standard
from v41_dual_report import verify_public
from v7_eval import get_plan

ROOT = REF / "rl-v7"
OUT = ROOT / "final"
ARMS = ("mpc21", "ppo1", "ppo2", "ppo3")


def verify_suite(name, plan, size):
    ids = {c["id"] for c in plan}
    check(len(ids) == len(plan) == size, name)
    if name in ("special", "half"):
        archived = list(map(json.loads, (OUT / f"{name}.jsonl").read_text().splitlines()))
        check(archived == plan, name)
    with gzip.open(OUT / f"{name}-full.tsv.gz", "rt") as f:
        rows = list(csv.DictReader(f, delimiter="\t"))
    pairs = {(r["id"], r["arm"]): r for r in rows}
    check(len(pairs) == len(rows) and set(pairs) == set(product(ids, ARMS)), name)
    if name == "public":
        verify_public(rows)
    changed = set()
    for case in ids:
        baseline = pairs[case, "mpc21"]["passed"] == "True"
        for arm in ARMS:
            r = pairs[case, arm]
            delta = int(r["passed"] == "True") - int(baseline)
            check(int(r["vs_mpc"]) == delta and r["half"] == str(name == "half"), (case, arm))
            if delta:
                changed.add(case)
    counts = [r for r in read(OUT / f"{name}-groups.tsv") if r["family"] == "all"]
    check(sum(int(r["n"]) for r in counts) == len(rows), name)
    for group in counts:
        selected = [r for r in rows if r["arm"] == group["arm"] and r["id"].split("/")[0] == group["tier"]]
        for key, value in (
            ("n", len(selected)),
            ("passed", sum(r["passed"] == "True" for r in selected)),
            ("early", sum(r["end"] != "time" for r in selected)),
            ("rescued", sum(r["vs_mpc"] == "1" for r in selected)),
            ("lost", sum(r["vs_mpc"] == "-1" for r in selected)),
        ):
            check(int(group[key]) == value, (name, group["tier"], group["arm"], key))
    return changed


def main():
    for line in (OUT / "sha256.txt").read_text().splitlines():
        sha, name = line.split("  ", 1)
        check(digest(OUT / name) == sha, name)
    for m in read(OUT / "freeze/frozen.tsv"):
        check(
            digest(OUT / "freeze" / m["file"])
            == m["sha256"]
            == digest(ROOT / "training" / m["arm"] / "actor.npy"),
            m["arm"],
        )
    public = get_plan(OUT, "public")
    changed = verify_suite("public", public, 352)
    verify_suite("half", [c for c in public if standard(c) or c["id"] in changed], 86)
    verify_suite("special", get_plan(OUT, "special"), 287)
    verify_suite("blind", get_plan(OUT, "blind"), 240)
    check(len(read(OUT / "drive.tsv")) == 296 and len(read(OUT / "windows.tsv")) == 435, "驾驶和驻车")
    check(all(r["cpu"] == "0" for r in read(OUT / "timing.tsv")), "时延")
    recovery = read(ROOT / "training/checks/recovery.tsv")
    check(
        len(recovery) == 192 and all(r["end"] == "time" and r["settled"] == "True" for r in recovery),
        "换向",
    )
    print("V7 冻结权重和清单一致，公开 352、半步长 86、专项 287、留出 240 的四方逐场判定与分层统计一致。")


if __name__ == "__main__":
    main()
