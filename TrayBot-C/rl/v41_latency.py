"""沿用 E6 的三条道路和传感时序，固定在单个逻辑核。"""

import os
import sys
from pathlib import Path

import numpy as np
from e6 import check, write
from eval_dagger import timing
from v41_dual import HOME, arms, batch


def benchmark(out):
    cpu = min(os.sched_getaffinity(0))
    os.sched_setaffinity(0, {cpu})
    out.mkdir()
    candidates = [
        (tag, 84100001 + i, HOME / path)
        for i in range(3)
        for tag, path in [(f"D{i + 1}", f"start/start-{i + 3}.npz"), (f"P{i + 1}", f"ppo/ppo-16-{i}.npz")]
    ]
    write(out / "inference.tsv", timing(candidates))
    plan = [
        {"id": f"latency/{i}", "spec": {"seed": 0, "speed": 1.2, **s}}
        for i, s in enumerate(
            [
                {"kind": "flat", "yaw": 0.6},
                {"kind": "route", "grade": 8, "mm": 10, "length": 6},
                {"kind": "step", "side": "left", "mm": 10},
            ]
        )
    ]
    rows = []
    for a in arms():
        results, _, samples = batch(plan, a, bench=True)
        check(all(r["end"] == "time" for r in results), a[0])
        for phase, k in [("motor", 1), ("decision", 10 if a[0] == "mpc21" else 5)]:
            t = samples[:, 1000::k, :].reshape(-1, 5)
            row = {"arm": a[0], "cpu": cpu, "phase": phase, "n": len(t)}
            for j, key in enumerate(("update", "control", "step")):
                row[key + "_p50"], row[key + "_p99"] = np.percentile(t[:, j], [50, 99])
            row["solves"] = int((t[:, 3] > 0).sum())
            row["over6ms"] = int((t[:, 3] > 6000).sum())
            rows.append(row)
    write(out / "timing.tsv", rows)
    print(len(rows), "windows on cpu", cpu)


if __name__ == "__main__":
    benchmark(Path(sys.argv[1]))
