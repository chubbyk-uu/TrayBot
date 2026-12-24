"""同场复测未做地形训练的平地策略，保留初版 V7 的原生道路成绩。"""

import csv
import gzip
import json
import sys
from pathlib import Path

import numpy as np
from e6 import REF, check, normalize, problems, write
from v5 import batches
from v752_eval import evaluate
from v753 import BASE


def roads(out, models=(("ema", BASE), ("park", REF / "rl-v753")), *, evaluate=evaluate):
    out.mkdir()
    original = REF / "rl-v7/transitions"
    with gzip.open(original / "plan.jsonl.gz", "rt") as f:
        plan = [json.loads(line) for line in f][15:]
    with gzip.open(original / "road.tsv.gz", "rt") as f:
        old = list(csv.DictReader(f, delimiter="\t"))[15:]
    check(
        len(plan) == len(old) == 48
        and [r["id"] for r in old] == [r["id"] for r in plan],
        "plan",
    )
    rows = []
    for arm, p in models:
        w = np.load(p / "actor.npy")
        for half in (False, True):
            for group in batches(plan):
                scores, x = evaluate([dict(normalize(c), half=half) for c in group], w)
                for c, m, t in zip(group, scores, x, strict=True):
                    issues = problems(m)
                    check(m["pass"] == (not issues), c)
                    if m["end"] != "time":
                        n = m["counts"]["physics"]
                        np.savez_compressed(
                            out / f"{arm}-{c['spec']['seed']}-{int(half)}.npz",
                            trace=t[
                                max(0, n - 2000 * (1 + half)) : n : 10 * (1 + half)
                            ],
                        )
                    rows.append(
                        {
                            "arm": arm,
                            "half": half,
                            "id": c["id"],
                            "end": m["end"],
                            "seconds": m["duration_s"],
                            "speed": m["speed_mae"],
                            "yaw": m["yaw_mae"],
                            "rms": m["ball_rms_mm"],
                            "peak": m["ball_peak_mm"],
                            "issues": "|".join(issues),
                            "passed": m["pass"],
                        }
                    )
            mask = [r for r in rows if r["arm"] == arm and r["half"] == half]
            print(
                arm,
                half,
                sum(r["passed"] for r in mask),
                sum(r["end"] == "time" for r in mask),
                sum(
                    r["passed"] and o["passed"] == "False"
                    for r, o in zip(mask, old, strict=True)
                ),
                sum(
                    not r["passed"] and o["passed"] == "True"
                    for r, o in zip(mask, old, strict=True)
                ),
            )
    write(out / "scores.tsv", rows)


if __name__ == "__main__":
    roads(Path(sys.argv[1]))
