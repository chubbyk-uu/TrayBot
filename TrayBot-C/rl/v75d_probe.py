"""只做复盘。在冻结策略的副本中分别移除速度积分、滤波等输入。"""

import gzip
import json
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import REF, check, normalize, read, write
from manual import commands, frozen, measure
from v5 import batches
from v74 import engine
from v74_eval import replay
from v75d import EXTRA, MEMORY


def probe(out):
    with gzip.open(REF / "rl-v7/transitions/plan.jsonl.gz", "rt") as f:
        plan = [json.loads(line) for line in f][15:]
    check(len(plan) == 48, "road plan")
    case = next(c for c in frozen() if c["id"] == "sport-log")
    cmd = commands(case)
    weights = np.load(REF / "rl-v75d/actor.npy")
    rows = []
    masks = [
        ("old", slice(None)),
        ("new", slice(0)),
        ("no_integral", 0),
        ("no_filter", 1),
        ("no_speed", slice(0, 2)),
        ("no_heading", slice(2, 4)),
        ("no_force_yaw", slice(4, 8)),
    ]
    jobs = []
    for label, mask in masks:
        w = weights.copy()
        w[-256 * EXTRA :].reshape(256, EXTRA)[:, mask] = 0
        for half in (False, True):
            jobs.append((label, w, half))

    def sport(job):
        label, w, half = job
        m, x = replay(case, w, MEMORY, half, cmd)
        return measure(case, label, half, m, x, cmd)

    out.mkdir()
    with ThreadPoolExecutor(12) as pool:
        sport_rows = list(pool.map(sport, jobs))
    write(out / "sport.tsv", sport_rows)
    sim = engine(MEMORY)
    paired = read(REF / "rl-v75d/roads/pairs.tsv")
    for label, w, half in jobs:
        baseline = {r["id"]: r for r in paired if r["half"] == str(half)}
        for group in batches(plan):
            cases = [dict(normalize(c), half=half) for c in group]
            reports, traces = sim(cases, w)
            for c, m, x in zip(group, reports, traces, strict=True):
                k = c["id"]
                if label in ("old", "new"):
                    check(
                        m["end"] == baseline[k][label + "_end"]
                        and m["ball_peak_mm"] == float(baseline[k][label + "_peak"]),
                        k,
                    )
                if baseline[k]["delta"] == "-1":
                    n = m["counts"]["physics"]
                    np.savez_compressed(
                        out / f"{label}-{c['spec']['seed']}-{int(half)}.npz",
                        trace=x[: n : 10 * (1 + half)],
                    )
                rows.append(
                    {
                        "arm": label,
                        "half": half,
                        "id": k,
                        "end": m["end"],
                        "passed": m["pass"],
                        "speed": m["speed_mae"],
                        "yaw": m["yaw_mae"],
                        "rms": m["ball_rms_mm"],
                        "peak": m["ball_peak_mm"],
                    }
                )
    write(out / "roads.tsv", rows)


if __name__ == "__main__":
    probe(Path(sys.argv[1]))
