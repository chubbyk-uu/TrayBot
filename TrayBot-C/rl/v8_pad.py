"""同一条飞智记录交叉换底盘、换托盘。只用于开发诊断。"""

import argparse
import gzip
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import manual
import numpy as np
from v8_archive import read, save, seal
from v8_baseline import tray_weights
from v8_stop import parent
from v76tray import frozen_chassis
from v76tray_eval import cases, simulate

REF = Path("reference/rl-v84")


def compare(job):
    name, drive, tray, case, half = job
    _, spec, cmd = case
    if drive is None:
        m, x, _ = manual.run(spec, ("mpc21", manual.weights("mpc21")), half, cmd)
    else:
        m, x = simulate(drive, tray, half, case)
    r = manual.measure(spec, name, half, m, x, cmd)
    # The event window is only a diagnostic. Never substitute it for the whole run.
    s = x[14000:18000]
    if spec["arena"] and len(s):
        r.update(
            window_ms=len(s),
            reverse_ms=int(np.sum((s[:, 6] < 0) & (s[:, 8] > 0.1))),
            min_v=float(s[:, 6].min()),
            lateral_mm=float(1000 * abs(s[:, 3]).max()),
            roll_deg=float(np.rad2deg(abs(s[:, 5]).max())),
            roll_nm=float(abs(s[:, 17]).max()),
        )
    return r


def coverage():
    with gzip.open(REF / "run/course.jsonl.gz", "rt") as f:
        specs = [s for line in f for s in json.loads(line)["specs"]]
    field = [s for s in specs if s["kind"] == "arena" and "knots" in s]
    hills = [s for s in field if s["spawn"] == 1]
    return {
        "all": len(specs),
        "flat_stick": sum("knots" in s and s["kind"] == "flat" for s in specs),
        "arena": len(field),
        "slope_start": len(hills),
        "max_abs_yaw": max(abs(k[2]) for s in hills for k in s["knots"]),
        "script_turn_uphill": sum(s["task"] == "turn_uphill" for s in specs),
    }


def run(out, train):
    out.mkdir()
    chassis = {"v76": frozen_chassis(), "8050": parent(8050)}
    trays = {
        "ppo": tray_weights()[2],
        "1500": np.load(REF / "run/checks/1500.npy"),
        "2000": np.load(REF / "run/new/tray.npy"),
        "3000": np.load(REF / "run/checks/3000.npy"),
    }
    if train:
        for j in [1700, 1850]:
            trays[str(j)] = np.load(train / f"ema-{j}.npy")
    pairs = [("mpc21", None, None)] + [
        (f"{k}-{a}", d, t) for k, d in chassis.items() for a, t in trays.items()
    ]
    drives = {c[1]["id"]: c for c in cases() if c[0].startswith("manual/")}
    np.testing.assert_array_equal(drives["pad"][2], drives["pad-arena"][2])
    jobs = [
        (*pair, drives[c], h)
        for pair in pairs
        for h in (False, True)
        for c in ("pad", "pad-arena", "sport-log")
    ]
    with ThreadPoolExecutor(16) as pool:
        rows = list(pool.map(compare, jobs))
    for old in read(REF / "review/arena.tsv"):
        tag = "8050-" + old["model"].split("-")[1]
        if tag[5:] not in trays:
            continue
        r = next(
            r
            for r in rows
            if r["arm"] == tag and str(r["half"]) == old["half"] and r["case"] == "pad-arena"
        )
        assert r["end"] == old["end"] and r["peak"] == float(old["arena_peak_mm"])
    save(out / "pairs.tsv.gz", rows)
    save(out / "coverage.tsv", [coverage()])
    seal(out)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--train", type=Path)
    a = p.parse_args()
    run(a.out, a.train)
