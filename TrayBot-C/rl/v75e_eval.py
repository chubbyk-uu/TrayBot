"""Check the frozen final EMA, then evaluate on identical clocks and development cases."""

import json
import sys
from pathlib import Path

import numpy as np
import torch
from e6 import REF, check, digest, read, write
from v75d_course import HORIZON, LANES
from v75d_eval import compare_frozen
from v75e import BASE, FEATURES, PARAMS
from v75e_course import BUDGET, SEED
from v75e_train import PILOT


def versus_d(out):
    old = read(REF / "rl-v75d/roads/scores.tsv")
    rows = []
    for a, b in zip(old, read(out / "roads/scores.tsv"), strict=True):
        check(all(a[k] == b[k] for k in ("id", "half", "arm")), b)
        rows.append(
            {
                "id": b["id"],
                "half": b["half"],
                **{
                    f"{tag}_{k}": r[k]
                    for tag, r in [("d", a), ("e", b)]
                    for k in ("end", "passed", "issues", "speed", "yaw", "rms", "peak")
                },
                "delta": int(b["passed"] == "True") - int(a["passed"] == "True"),
            }
        )
    check(len(rows) == 96, "road count")
    write(out / "roads/vs_d.tsv", rows)
    for h in ("False", "True"):
        p = [r for r in rows if r["half"] == h]
        print(
            "vs D",
            h,
            "gained",
            sum(r["delta"] > 0 for r in p),
            "lost",
            sum(r["delta"] < 0 for r in p),
        )


def evaluate(src, out):
    torch.set_num_threads(1)
    cfg = json.loads((src / "config.json").read_text())
    version = cfg["version"]
    seed, budget, flags, params = {
        "7.5-E2": (650000000, PILOT, FEATURES, PARAMS),
        "7.5-E4": (SEED, BUDGET, FEATURES, PARAMS),
    }[version]
    check(
        cfg["seed"] == seed
        and cfg["features"] == flags
        and cfg["batches"] == budget
        and cfg["steps"] == budget * HORIZON * LANES
        and cfg["parent"] == digest(BASE)
        and cfg["actor"] == digest(src / "actor.npy"),
        "config",
    )
    w = np.load(src / "actor.npy")
    old = np.load(BASE)
    np.testing.assert_array_equal(w[:-params], old)
    check(np.isfinite(w).all(), "actor")
    compare_frozen(
        src, out, old, w, flags, "v" + version.lower().replace(".", "").replace("-", "")
    )
    versus_d(out)


if __name__ == "__main__":
    evaluate(*map(Path, sys.argv[1:]))
