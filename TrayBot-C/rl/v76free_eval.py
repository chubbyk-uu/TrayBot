"""自由球道路对照。复用 2a 原生评分，联合组必须加载同一批底盘与托盘。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import batch, check
from v76pure_eval import save
from v76pure_sample import CHASSIS, SPLIT_TRAY, TRAY
from v76tray import frozen_chassis
from v76tray_eval import cases, evaluate, summarize


def actors(path, arm, joint):
    wheel_path = path / f"chassis-{arm}.npy"
    if wheel_path.exists() != joint:
        raise ValueError("checkpoint and --joint disagree")
    if joint:
        w = np.load(wheel_path)
    else:
        w = frozen_chassis()
    tray = np.load(path / f"{arm}.npy")
    check(tray.shape in ((TRAY,), (SPLIT_TRAY,)) and tray.dtype == np.float32 and np.isfinite(tray).all(), arm)
    check(w.shape == (CHASSIS,) and w.dtype == np.float32 and np.isfinite(w).all(), arm)
    return w, tray


def run(path, out, joint=False, screen=False, workers=16):
    out.mkdir()
    scores, summary = [], []
    with ThreadPoolExecutor(workers) as pool:
        for arm in (("ema",) if screen else ("ema", "raw")):
            w, tray = actors(path, arm, joint)
            for half in ((False,) if screen else (False, True)):
                jobs = [(None if screen else out, arm, w, tray, half, c) for c in cases()]
                rows = list(pool.map(evaluate, jobs))
                scores.extend(rows)
                summary.append(summarize(rows, False))
    save(out/"scores.tsv", scores)
    save(out/"summary.tsv", summary)
    for row in summary:
        print(row)


def mpc(out, workers):
    plan = [(name, spec) for name, spec, _ in cases()
            if name.split("/")[0] in ("M3", "brake", "slalom", "road")]
    assert len(plan) == 117
    rows = []
    for half in (False, True):
        specs = [dict(id=name, spec={**{k:v for k,v in spec.items() if k != "profile"}, "half":half})
                 for name, spec in plan]
        for i in range(0, len(specs), 12):
            chunk = specs[i:i+12]
            reports, _, _ = batch(chunk, "mpc21", jobs=workers)
            for c, r in zip(chunk, reports, strict=True):
                s = c["spec"]
                rows.append(dict(half=half, id=c["id"], seed=s["seed"], target=s["speed"],
                                 passed=r["pass"], seconds=r["duration_s"],
                                 rms=r["ball_rms_mm"], peak=r["ball_peak_mm"],
                                 speed=r["speed_mae"], yaw=r["yaw_mae"], stop=r["stop_mae"], end=r["end"]))
    save(out, rows)
    print("V2.1", len(rows), "cases")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--mpc", action="store_true")
    src.add_argument("--source", type=Path)
    p.add_argument("--joint", action="store_true")
    p.add_argument("--screen", action="store_true")
    p.add_argument("--workers", type=int, default=16)
    args = p.parse_args()
    if args.mpc:
        mpc(args.out, args.workers)
    else:
        run(args.source, args.out, args.joint, args.screen, args.workers)
