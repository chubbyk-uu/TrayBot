"""只评 Stage 3 末批。和各自的 Stage 2 起点逐场配对。"""

import json
import sys
from pathlib import Path

import numpy as np
import torch
from e6 import REF, check, digest, read, write
from v72_diagnose import parked_spectrum, trace_windows
from v72_gate import gate
from v72_train import stationary
from v74 import WORLD, engine
from v74_compare import pad_check
from v74_eval import compare, manual
from v75c import TOTAL
from v753 import BASE, RETENTION, calibrate
from v753_eval import study
from v753_roads import roads

PREVIOUS = REF / "rl-v753"


def road_pairs(out, arms=("ema", "park")):
    old = read(PREVIOUS / "roads/scores.tsv")
    old = [r for r in old if r["arm"] in arms]
    new = read(out / "scores.tsv")
    check(len(old) == len(new) == len(arms) * 2 * 48, "road count")
    pairs = []
    for a, b in zip(old, new, strict=True):
        keys = {k: a[k] for k in ("arm", "half", "id")}
        check(all(b[k] == v for k, v in keys.items()), keys)
        delta = int(b["passed"] == "True") - int(a["passed"] == "True")
        pairs.append(
            {
                **keys,
                **{
                    f"{tag}_{k}": r[k]
                    for tag, r in [("old", a), ("new", b)]
                    for k in (
                        "end",
                        "passed",
                        "issues",
                        "seconds",
                        "speed",
                        "yaw",
                        "rms",
                        "peak",
                    )
                },
                "delta": delta,
            }
        )
    write(out / "pairs.tsv", pairs)
    rows = []
    for arm in arms:
        for half in ("False", "True"):
            sub = [r for r in pairs if r["arm"] == arm and r["half"] == half]
            check(len({r["id"] for r in sub}) == 48, "duplicate id")
            passed = [r for r in sub if r["old_passed"] == r["new_passed"] == "True"]
            row = {
                "arm": arm,
                "half": half,
                "rescued": sum(r["delta"] > 0 for r in sub),
                "lost": sum(r["delta"] < 0 for r in sub),
                "shared": len(passed),
            }
            for tag in ["old", "new"]:
                row[tag + "_passed"] = sum(r[tag + "_passed"] == "True" for r in sub)
                row[tag + "_complete"] = sum(r[tag + "_end"] == "time" for r in sub)
                for k in ("rms", "peak", "speed", "yaw"):
                    row[tag + "_shared_" + k] = (
                        np.mean([float(r[tag + "_" + k]) for r in passed])
                        if passed
                        else "NA"
                    )
            rows.append(row)
    write(out / "summary.tsv", rows)


def evaluate(src, out):
    torch.set_num_threads(1)
    cfg = json.loads((src / "config.json").read_text())
    check(
        cfg["stage"] == 3
        and cfg["steps"] == TOTAL * 6144
        and cfg["features"] == WORLD
        and cfg["retention"] == RETENTION,
        "incomplete Stage 3",
    )
    models = []
    for name in ("ema", "park"):
        path = src / name
        a = json.loads((path / "config.json").read_text())
        check(
            a == dict(cfg, final_actor=name, actor_sha256=digest(path / "actor.npy")),
            name,
        )
        models.append((name, np.load(path / "actor.npy")))
    np.testing.assert_array_equal(
        calibrate(models[0][1], [RETENTION] * 4), models[1][1]
    )
    out.mkdir()
    roads(out / "roads", [(name, src / name) for name, _ in models])
    road_pairs(out / "roads")
    sim = engine(WORLD)
    for (name, w), base in zip(models, (BASE, PREVIOUS), strict=True):
        path, folder = src / name, out / name
        gate(path / "actor.npy", folder, evaluate=sim)
        write(
            folder / "stand.tsv",
            [r for h in (False, True) for r in stationary(w, h, evaluate=sim)],
        )
        trace_windows(path, folder, folder)
        parked_spectrum(path, folder, folder, evaluate=sim)
        manual(path, folder, WORLD, "v75c-" + name)
        compare(folder, base)
    pad_check(["ema", "park"], [w for _, w in models], [WORLD, WORLD], out)
    study(out / "extended", models)
    print(
        "双步长平地门槛",
        all(r["proceed"] for r in json.loads((out / "park/verdict.json").read_text())),
    )


if __name__ == "__main__":
    evaluate(*map(Path, sys.argv[1:]))
