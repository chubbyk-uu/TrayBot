"""固定球纵向冲量与同初态无推配对。分离受推偏差与原有跟踪误差。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, write
from v761_eval import simulate
from v761b_eval import BASE, roads


def paired(job):
    arm, w, half, name, spec = job
    s = dict(spec, half=half, profile="level", audit=True)
    m, x = simulate(w, s)
    b, z = simulate(w, dict(s, challenge={}))
    k = 1 + int(half)
    start = 5000 * k
    np.testing.assert_array_equal(x[:start], z[:start])
    indices = np.flatnonzero(x[:, 37])
    np.testing.assert_array_equal(indices, np.arange(start, start + 50 * k))
    stop = 5800 * k
    check(min(len(x), len(z)) >= stop, name)
    out = {
        "arm": arm,
        "half": half,
        "id": name,
        "speed": m["speed_mae"],
        "no_push": b["speed_mae"],
    }
    # Row j is the state at the end of physics step j. Keep the original
    # left-closed, right-open score window even when integrating at 0.5 ms.
    for label, lo, hi in [("impact", 0, 200), ("recovery", 200, 800)]:
        window = slice(start + lo * k - 1, start + hi * k - 1)
        v = x[window, 6]
        dv = v - z[window, 6]
        out[label + "_mae"] = np.abs(v - s["speed"]).mean()
        out[label + "_no_push"] = np.abs(z[window, 6] - s["speed"]).mean()
        out[label + "_delta"] = np.abs(dv).mean()
        out[label + "_signed"] = dv.mean()
    e = x[4500 * k - 1 : stop - 1, 6] - s["speed"]
    check(abs(np.abs(e).mean() - m["speed_mae"]) < 1e-8, name)
    exceeded = np.flatnonzero(np.cumsum(abs(e)) > 130 * k)
    out["budget_exhausted_ms"] = exceeded[0] / k - 500 if len(exceeded) else None
    # First change in measured wheel effort vs. same trajectory without a push.
    delta = x[start:stop, 14:16] - z[start:stop, 14:16]
    moved = np.flatnonzero(abs(delta).max(1) > 0.01)
    out["response_ms"] = moved[0] / k if len(moved) else None
    out["peak_delta_nm"] = abs(delta).max()
    out["sat_ms"] = x[start:stop, 31].sum() / k
    return out


def run(weights, out, *, baseline=BASE, labels=("1a", "1b")):
    jobs = [
        (arm, w, h, n, s)
        for arm, w in [(labels[0], np.load(baseline)), (labels[1], np.load(weights))]
        for h in (False, True)
        for n, s in roads()
        if "push_x_Ns" in s.get("challenge", {})
    ]
    with ThreadPoolExecutor(8) as pool:
        rows = list(pool.map(paired, jobs))
    check(len(rows) == 16, "longitudinal pairs")
    write(out, rows)


if __name__ == "__main__":
    run(Path(sys.argv[1]), Path(sys.argv[2]))
