"""分开核对起步、评分窗和后段跟踪，保留同一辆车的原始参考。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, write
from v761_eval import make_plan, simulate
from v761c import BASE


def trace(job):
    arm, w, half, name, spec = job
    m, x = simulate(w, dict(spec, half=half, audit=True))
    k = 1 + int(half)
    check(m["end"] == "time", name)
    row = {"arm": arm, "half": half, "id": name}
    for field, t0, t1 in [
        ("launch", 2000, 4500),
        ("score", 4500, 5800),
        ("late", 9500, 11000),
        ("total", 2000, 11000),
    ]:
        window = x[t0 * k - 1 : t1 * k - 1]
        error = window[:, 6] - (3.0 if field == "score" else window[:, 8])
        row[field] = abs(error).mean()
        row[field + "_signed"] = error.mean()
    check(abs(m["speed_mae"] - row["score"]) < 1e-8, name)
    t = x[2000 * k - 1 : 5800 * k - 1]
    row["max_pitch_deg"] = np.rad2deg(abs(t[:, 13]).max())
    row["wheel_nm"] = abs(t[:, 14:16]).max()
    row["wheel_sat_ms"] = t[:, 31].sum() / k
    for label, fraction in [("t90", 0.9), ("t98", 0.98)]:
        hits = np.flatnonzero(t[:, 6] >= 3 * fraction)
        row[label] = hits[0] / (1000 * k) if len(hits) else None
    return row


def run(path, out, candidate="1c"):
    group = [
        (n, s)
        for n, s, _ in make_plan()
        if n.startswith("M3/") and s.get("speed") == 3 and s["profile"] == "level"
    ]
    check(len(group) == 10, "fast M3")
    jobs = [
        (arm, w, h, n, s)
        for arm, w in [("1b", np.load(BASE)), (candidate, np.load(path))]
        for h in (False, True)
        for n, s in group
    ]
    with ThreadPoolExecutor(8) as pool:
        write(out, list(pool.map(trace, jobs)))


if __name__ == "__main__":
    run(Path(sys.argv[1]), Path(sys.argv[2]))
