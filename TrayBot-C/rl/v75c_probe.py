"""对照新丢场次的测速窗。只在诊断副本中移除路面起伏，保留车辆、传感和载荷。"""

import gzip
import json
import sys
from pathlib import Path

import numpy as np
from e6 import REF, check, normalize, read, write
from v74 import WORLD, engine
from v75c_eval import PREVIOUS


def probe(root, out):
    pairs = read(root / "roads/pairs.tsv")
    losses = {r["id"] for r in pairs if r["arm"] == "park" and r["delta"] == "-1"}
    with gzip.open(REF / "rl-v7/transitions/plan.jsonl.gz", "rt") as f:
        cases = {c["id"]: normalize(c) for c in map(json.loads, f) if c["id"] in losses}
    check(cases.keys() == losses and 0 < len(losses) <= 12, "diagnostic set")
    rows = []
    for arm, src in (("old", PREVIOUS), ("new", root / "park")):
        w = np.load(src / "actor.npy")
        for h in (False, True):
            specs = []
            for s in cases.values():
                flat = {
                    k: v
                    for k, v in s.items()
                    if k not in ("mm", "length", "side", "sharp", "grade", "start")
                }
                specs.extend([dict(s, half=h), dict(flat, kind="flat", half=h)])
            reports, traces = engine(WORLD)(specs, w)
            for k, (m, x, s) in enumerate(zip(reports, traces, specs, strict=True)):
                key = list(cases)[k // 2]
                dt = 1 + int(h)
                n = m["counts"]["physics"]
                vel = x[4500 * dt - 1 : min(5800 * dt, n) - 1, 0].astype(float)
                err = vel - s["speed"]
                if len(err):
                    check(abs(abs(err).mean() - m["speed_mae"]) < 1.0e-6, key)
                if not k % 2:
                    ref = next(
                        r
                        for r in pairs
                        if r["arm"] == "park" and r["id"] == key and r["half"] == str(h)
                    )
                    check(
                        m["end"] == ref[arm + "_end"]
                        and m["ball_peak_mm"] == float(ref[arm + "_peak"]),
                        key,
                    )
                rows.append(
                    {
                        "id": key,
                        "half": h,
                        "arm": arm,
                        "surface": s["kind"],
                        "target": s["speed"],
                        "speed_samples": len(err),
                        "signed": err.mean() if len(err) else None,
                        "mae": m["speed_mae"],
                        "yaw": m["yaw_mae"],
                        "peak": m["ball_peak_mm"],
                        "duration": m["duration_s"],
                        "end": m["end"],
                    }
                )
    write(out, rows)


if __name__ == "__main__":
    probe(*map(Path, sys.argv[1:]))
