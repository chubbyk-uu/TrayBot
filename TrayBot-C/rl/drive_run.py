"""整局从起点回放。归档物理拍统计，保留 5 ms 离线诊断片段供复核。"""

import argparse
import gzip
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from drive_coverage import policies
from drive_suite import WEIGHTS, inputs, trace
from v8_archive import save


def capture(d, end, fixed, half):
    hz = 2000 if half else 1000
    n = len(d["v"])
    x, y = d["x"], d["y"]
    r = 1000 * np.hypot(d["bx"], d["by"])
    j = int(np.argmax(r)) if not fixed else int(np.argmax(abs(d["roll"])))
    stop = n >= hz and not (d["raw_v"][-hz:].any() or d["raw_w"][-hz:].any())
    out = dict(end=end, seconds=n/hz, end_x=x[-1], end_y=y[-1],
               peak_s=(j+1)/hz, peak_x=x[j], peak_y=y[j], peak_mm=r.max(),
               bx_mm=d["bx"][j]*1000, by_mm=d["by"][j]*1000,
               rms_mm=np.sqrt(np.mean(r*r)), lean_deg=np.rad2deg(d["lean"].max()),
               stop_mae=abs(d["v"][-hz:]).mean() if stop and end == "time" else "",
               wrong_way_s=np.sum((d["raw_v"] > .5) & (d["v"] < -.1))/hz,
               recovery_s=d["recovery"].sum()/hz,
               air_l_ms=np.sum(d["nl"] <= 0)*1000/hz, air_r_ms=np.sum(d["nr"] <= 0)*1000/hz,
               wheel_sat_ms=np.maximum(d["sat_l"], d["sat_r"]).sum()*1000/hz)
    for key in ("raw", "ref", "demand"):
        out[key+"_v_mae"] = abs(d["v"] - d[key+"_v"]).mean()
        out[key+"_w_mae"] = abs(d["yaw"] - d[key+"_w"]).mean()
    issues = [] if end == "time" else [end]
    for key, limit in (("peak_mm", 100), ("rms_mm", 30), ("ref_v_mae", .1),
                       ("ref_w_mae", .1), ("stop_mae", .05)):
        if out[key] != "" and out[key] > limit:
            issues.append(key)
    out["issues"] = ",".join(issues)
    for axis, joint, torque in (("p","pitch","p"), ("r","roll","roll")):
        out[joint+"_deg"] = np.rad2deg(abs(d[joint]).max())
        out[joint+"_sat_ms"] = d["sat_"+torque].sum()*1000/hz
        out[joint+"_tau"] = abs(d["tau_"+torque]).max()
        out[joint+"_rate"] = abs(d["rate_"+axis]).max()
        out[joint+"_plan_deg"] = np.rad2deg(abs(d["target_"+axis]-d["goal_"+axis]).max())
        out[joint+"_error_deg"] = np.rad2deg(abs(d["goal_"+axis]-d["g"+axis]).max())
    for key, val in out.items():
        if isinstance(val, (float, np.floating)):
            out[key] = round(float(val), 7)
    return out


def cases(path=WEIGHTS/"plan.jsonl.gz"):
    with gzip.open(path, "rt") as f:
        return [json.loads(line) for line in f]


def run(out, workers, path):
    import hashlib
    specs = cases(path)
    for s in specs:
        cmd, us = inputs(s)
        if (hashlib.sha256(cmd.astype("<f8")).hexdigest() != s["command_sha256"]
                or us != s["duration_us"]):
            raise ValueError(s["id"])
    agents = {"mpc21": None, **policies()}
    out.mkdir(parents=True)
    (out/"traces").mkdir()

    def one(job):
        i, arm, fixed, half = job
        s = specs[i]
        end, d = trace(s, half, fixed, agents[arm])
        key = f"{i:04d}-{arm}-{int(fixed)}-{int(half)}"
        row = dict(key=key, id=s["id"], group=s["group"], sport=int(s["sport"]), arm=arm,
                   fixed=int(fixed), dt=1/(1+half), **capture(d, end, fixed, half))
        # Columns are in drive_fields order. Use end-of-interval measurements.
        # Only postprocessing uses these reduced samples. Counts above use every physics tick.
        step = 5*(1+half)
        data = np.stack([v[step-1::step] for v in d.values()], axis=1).astype("<f4")
        np.save(out/"traces"/key, data)
        return row

    jobs = [(i, a, f, h) for i in range(len(specs)) for a in agents
            for f in (False, True) for h in (False, True)]
    rows = []
    for long, threads in [(True, min(5, workers)), (False, workers)]:
        subset = [j for j in jobs if (specs[j[0]]["duration_us"] > 65_000_000) == long]
        with ThreadPoolExecutor(threads) as pool:
            for row in pool.map(one, subset):
                rows.append(row)
        save(out / ("long.tsv" if long else "scores.tsv.gz"), sorted(rows, key=lambda r:r["key"]))
    print(len(specs), len(rows), "complete")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("--workers", type=int, default=16)
    parser.add_argument("--plan", type=Path, default=WEIGHTS/"plan.jsonl.gz")
    args = parser.parse_args()
    run(args.out, args.workers, args.plan)
