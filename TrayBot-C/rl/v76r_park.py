"""离线复核驻车慢漂。只在内存副本屏蔽或反转位移输入，不用于选模或放行。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, write
from v76r import center
from v76r_review import response
from v761_eval import evaluate, make_plan, simulate
from v761c import BASE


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
        "drift_gain": slopes["drift"] * {"mask": 0, "flip": -1}.get(arm, 1),
    }
    for t in (8, 16, 32, 64, 96, 128):
        row[f"x{t}_mm"] = x[t * 1000 - 1, 10] * 1000 if len(x) >= 1000 * t else None
    return row


def variants(path):
    w = np.load(path)
    marked, _ = center(w)
    mask = marked.copy()
    mask[: 134 * 256].reshape(256, 134)[:, 123] = 0
    flip = marked.copy()
    flip[: 134 * 256].reshape(256, 134)[:, 123] *= -1
    return w, marked, mask, flip


def push(path, out):
    _, marked, mask, flip = variants(path)

    def one(job):
        arm, w, force, half = job
        spec = {
            "kind": "flat",
            "height": 830,
            "mode": "fixed_mass",
            "speed": 1.2,
            "test": "stand",
            "seed": 0,
            "ms": 128000,
            "half": half,
        }
        if force:
            spec["push"] = force
        m, x = simulate(w, spec)
        r = {
            "arm": arm,
            "force_N": force,
            "half": half,
            "end": m["end"],
            "peak_mm": 1000 * m["max_travel_m"],
        }
        for t in (3, 8, 16, 32, 64, 128):
            r[f"x{t}_mm"] = x[t * 1000 - 1, 10] * 1000 if len(x) >= 1000 * t else None
        return r

    jobs = [
        (arm, w, f, h)
        for arm, w in (
            ("1b", np.load(BASE)),
            ("center", marked),
            ("mask", mask),
            ("flip", flip),
        )
        for f in (-9, 0, 9)
        for h in (False, True)
    ]
    with ThreadPoolExecutor(8) as pool:
        write(out, list(pool.map(one, jobs)))


def run(path, out):
    w, marked, mask, flip = variants(path)
    jobs = []
    cases = [(name, s) for name, s, _ in make_plan() if name.startswith("park/")]
    for (name, s), g in zip(cases, response(marked), strict=True):
        check(
            s["height"] == g["height"]
            and (s["mode"] == "linear_density") == g["density"],
            name,
        )
        for arm, weights in (
            ("raw", w),
            ("center", marked),
            ("mask", mask),
            ("flip", flip),
        ):
            jobs.append((arm, weights, name, s, g))
    with ThreadPoolExecutor(8) as pool:
        rows = list(pool.map(trace, jobs))
    write(out, rows)
    for arm in ("raw", "center", "mask", "flip"):
        group = [r for r in rows if r["arm"] == arm]
        print(arm, sum(r["passed"] for r in group), max(r["net_mm"] for r in group))


def regression(path, out):
    # Post-hoc sign diagnostic only. Do not export weights or change the gate.
    out.mkdir()
    flip = variants(path)[3]
    plan = make_plan()
    jobs = [(out, "flip", flip, half, case) for half in (False, True) for case in plan]
    check(len(jobs) == 656, "paired flip plan")
    with ThreadPoolExecutor(16) as pool:
        rows = list(pool.map(evaluate, jobs))
    write(out / "scores.tsv", rows, list(dict.fromkeys(k for r in rows for k in r)))


def brake(path, out):
    # Same reverse deck motion, 3 m/s brake. Comparison only, no policy inputs.
    spec = next(
        s
        for n, s, _ in make_plan()
        if n.startswith("brake/") and s["speed"] == 3 and s["profile"] == "reverse"
    )
    _, marked, _, flip = variants(path)
    rows = []
    for arm, net in (("1b", np.load(BASE)), ("R", marked), ("flip", flip)):
        m, x = simulate(net, dict(spec, audit=True))
        window = x[10999:11725]
        for ms in range(11000, 11731, 100):
            if ms > len(x):
                break
            t = x[ms - 1]
            rows.append(
                {
                    "arm": arm,
                    "ms": ms,
                    "v": t[6],
                    "ref": t[8],
                    "pitch": np.rad2deg(t[13]),
                    "goal_p": np.rad2deg(t[22]),
                    "joint_p": np.rad2deg(t[0]),
                    "wheel": t[14:16].mean(),
                    "deck": t[16],
                    "lock": t[25],
                    "end": m["end"],
                    "sat_ms": np.count_nonzero(window[:, 31:33].any(axis=1)),
                }
            )
    write(out, rows)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("source", type=Path)
    cli.add_argument("out", type=Path)
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument("--push", action="store_true")
    mode.add_argument("--regression", action="store_true")
    mode.add_argument("--brake", action="store_true")
    args = cli.parse_args()
    job = (
        regression
        if args.regression
        else push
        if args.push
        else brake
        if args.brake
        else run
    )
    job(args.source, args.out)
