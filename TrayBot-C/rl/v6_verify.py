"""只在开发工况复跑冻结外环，留出只检查归档，不重新评分。"""

import gzip
import json
from e6 import REF, ROOT, read, digest, check, FIELDS
from v6_eval import models, generate, SEED, fingerprint
from v6 import run
from v6_pool import cases


def verify():
    home = REF / "rl-v6"
    info = home / "freeze"
    seal = json.loads((info / "seal.json").read_text())
    check(digest(info / "frozen.tsv") == seal["actors"], "模型摘要")
    for f, key in seal["hashes"].items():
        check(digest(ROOT / f) == key, f)
    plan = list(map(json.loads, (info / "blind.jsonl").read_text().splitlines()))
    check(plan == generate(SEED) and fingerprint(plan) == seal["manifest"], "留出清单")
    scores = {(r["arm"], r["seed"], r["id"], r["half"]): r for r in read(info / "dev.tsv")}
    check(len(scores) == 2304, "开发记录")
    for arm, hz, w in models(info):
        if w is None:
            continue
        seed = next(
            r["file"].split("-")[1].split(".")[0] for r in read(info / "frozen.tsv") if r["arm"] == arm
        )
        for half in (False, True):
            sample = [dict(c, spec=dict(c["spec"], half=half)) for c in cases(102000000, 12)]
            b = run(sample, hz, w)
            for r in b.rows:
                prior = scores[arm, seed, r["id"], str(half)]
                for k in FIELDS:
                    check(prior[k] == ("" if r[k] is None else str(r[k])), (arm, r["id"], k))
    print("冻结模型和双步长开发记录一致，192 场")
    for suite in ("special", "public", "blind", "half"):
        groups = read(home / f"{suite}-groups.tsv")
        n = sum(int(r["n"]) for r in groups if r["family"] == "all")
        for name in ("full", "shared", "impact"):
            with gzip.open(home / f"{suite}-{name}.tsv.gz", "rt") as f:
                check(sum(1 for _ in f) == n + 1, (suite, name))
        print(suite, n)


if __name__ == "__main__":
    verify()
