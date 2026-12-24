"""1b 的训练过程、停车、慢记忆和云台反作用复核。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, read, write
from v761_eval import evaluate, make_plan
from v761_review import diagnose, pulses, sensitivity


def passed(r):
    return r["passed"] == "True"


def progress(directory, out):
    rows, paired = [], []
    baseline = {}
    for i in [50, 500, 1000, 1500, 2000]:
        road = read(directory / f"roads-{i}.tsv")
        flat = read(directory / f"flat-{i}.tsv")
        rest = [r for r in flat if r["id"].startswith("park/")]
        checks = [r for r in flat if not r["id"].startswith("park/")]
        check((len(road), len(checks), len(rest)) == (48, 69, 18), "monitor incomplete")
        by_id = {r["id"]: r for r in road}
        check(len(by_id) == 48, "duplicate checkpoint road")
        if not baseline:
            baseline = by_id
        check(baseline.keys() == by_id.keys(), "different checkpoint roads")
        for name, r in by_id.items():
            b = baseline[name]
            check(b["seed"] == r["seed"], "changed checkpoint seed")
            paired.append(
                {
                    "batch": i,
                    "delta_pass": int(passed(r)) - int(passed(b)),
                    "delta_complete": int(r["end"] == "time") - int(b["end"] == "time"),
                    **{
                        k: r[k]
                        for k in (
                            "id",
                            "seed",
                            "end",
                            "seconds",
                            "passed",
                            "issues",
                            "speed",
                            "yaw",
                            "stop",
                            "lean",
                        )
                    },
                }
            )
        x = [r for r in road if r["axis"] == "x"]
        check(len(x) == 4, "missing longitudinal pushes")
        rows.append(
            {
                "batch": i,
                "pass": sum(map(passed, road)),
                "complete": sum(r["end"] == "time" for r in road),
                "flat": sum(map(passed, checks)),
                "park": sum(map(passed, rest)),
                "net_mm": max(float(r["net_mm"]) for r in rest),
                "push": sum(map(passed, x)),
                **{
                    k: np.mean([float(r[k]) for r in x])
                    if all(r[k] for r in x)
                    else None
                    for k in ("before", "impact", "recovery", "speed")
                },
                "push_complete": sum(r["end"] == "time" for r in x),
            }
        )
    write(out / "progress.tsv", rows)
    write(out / "changes.tsv", paired)


def review(directory):
    gate = directory / "gate"
    out = directory / "review"
    out.mkdir()
    progress(directory / "monitor", out)
    w = np.load(gate / "actor.npy")
    write(out / "sensitivity.tsv", sensitivity(w))
    write(out / "pulses.tsv", pulses(w))
    diagnose(w, gate)
    # Mask only the six slow-memory columns. Include turns, reversals and restart.
    ablated = w.copy()
    ablated[: 256 * 134].reshape(256, 134)[:, 128:] = 0
    probes = [
        c for c in make_plan() if c[1].get("profile") == "level" or c[2] is not None
    ]
    jobs = [(out, "no_memory", ablated, h, c) for h in (False, True) for c in probes]
    with ThreadPoolExecutor(12) as p:
        rows = list(p.map(evaluate, jobs))
    write(out / "ablation.tsv", rows, list(dict.fromkeys(k for r in rows for k in r)))
    print(len(rows), "no-memory trials")


if __name__ == "__main__":
    review(Path(sys.argv[1]))
