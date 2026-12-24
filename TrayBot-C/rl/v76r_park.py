"""离线复核驻车慢漂。只在内存副本屏蔽位移输入，不用于选模或放行。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, write
from v76r import center
from v76r_review import response
from v761_eval import make_plan, simulate


def trace(job):
    arm, w, name, spec, slopes = job
    m, x = simulate(w, spec)
    lock = np.flatnonzero(x[:, 25] > 0.5)
    pitch = np.degrees(x[19::20, 0][-1200:].std()) if len(x) >= 20 else None
    net = 1000 * np.linalg.norm(x[-1, 10:12])
    row = {
        "arm": arm,
        "case": name,
        "end": m["end"],
        "seconds": len(x) / 1000,
        "passed": m["end"] == "time" and net < 10 and pitch < 0.2,
        "latch_s": lock[0] / 1000 if len(lock) else None,
        "net_mm": net,
        "peak_mm": 1000 * m["max_travel_m"],
        "pitch_deg": pitch,
        "final_mps": x[-24000:, 6].mean(),
        "initial_bias": slopes["mu"],
        "drift_gain": slopes["drift"] if arm != "mask" else 0,
    }
    for t in (8, 16, 32, 64, 96, 128):
        row[f"x{t}_mm"] = x[t * 1000 - 1, 10] * 1000 if len(x) >= 1000 * t else None
    return row


def run(path, out):
    w = np.load(path)
    marked, _ = center(w)
    mask = marked.copy()
    mask[: 134 * 256].reshape(256, 134)[:, 123] = 0
    jobs = []
    cases = [(name, s) for name, s, _ in make_plan() if name.startswith("park/")]
    for (name, s), g in zip(cases, response(marked), strict=True):
        check(
            s["height"] == g["height"]
            and (s["mode"] == "linear_density") == g["density"],
            name,
        )
        for arm, weights in (("raw", w), ("center", marked), ("mask", mask)):
            jobs.append((arm, weights, name, s, g))
    with ThreadPoolExecutor(8) as pool:
        rows = list(pool.map(trace, jobs))
    write(out, rows)
    for arm in ("raw", "center", "mask"):
        group = [r for r in rows if r["arm"] == arm]
        print(arm, sum(r["passed"] for r in group), max(r["net_mm"] for r in group))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("source", type=Path)
    cli.add_argument("out", type=Path)
    args = cli.parse_args()
    run(args.source, args.out)
