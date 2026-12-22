"""E2.5-F 分解跟速误差，复核累计航向角是否越过输入限幅。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path

import numpy as np

from bc_eval import table, weights
from dagger import SEEDS
from e0 import ROOT, load_plan, new_run_target
from student import CHANNELS, HISTORY, INPUTS, sample

ARCHIVE = ROOT/"reference/rl-e25f"


def measure(case, half, policy, expected):
    rows, data, log = sample([dict(case["spec"], half=half)], trace=not half, **policy)
    r = rows[0]
    if r["end"] != "time" or str(r["pass"]) != expected["passed"]:
        raise ValueError(f"未复现归档 {case['id']}")
    for key in ("speed_mae", "yaw_mae", "ball_rms_mm", "ball_peak_mm", "stop_mae"):
        if r[key] != float(expected[key]):
            raise ValueError(f"归档指标不符 {case['id']} {key}")
    # Angle is updated after emitting the current feature. Include the final update in the bound.
    y = data[0, :, HISTORY-CHANNELS+6].astype(float)
    angle = np.r_[0., np.cumsum(y*.6/policy["hz"])]
    np.testing.assert_allclose(np.clip(angle[:-1]/.25, -4, 4), data[0, :, INPUTS], atol=3e-7)
    result = dict(mode=expected["mode"], seed=expected["seed"], half=half, id=case["id"],
                  passed=r["pass"], max_angle_rad=abs(angle).max(), clipped=int((abs(angle[:-1]) >= 1).sum()),
                  end_angle_rad=angle[-1], speed_mae=r["speed_mae"], target=case["spec"]["speed"],
                  entry_mps=r["road"]["entry_mps"], entry_s=r["road"]["entry_s"])
    # The trace samples the first integration step per motor tick. At 0.5 ms that
    # omits every other speed sample used by Evaluation, so retain its native score.
    if half:
        result.update(first_mae="NA", last_mae="NA", underspeed="NA", overspeed="NA")
    else:
        # Evaluation::onFrame uses previousForward in the fixed 4.5–5.8 s window.
        error = log[4499:5799, 21]-case["spec"]["speed"]
        np.testing.assert_allclose(abs(error).mean(), r["speed_mae"], rtol=1e-10)
        result.update(first_mae=abs(error[:500]).mean(), last_mae=abs(error[500:]).mean(),
                      underspeed=np.maximum(-error, 0).mean(), overspeed=np.maximum(error, 0).mean())
    return result


def run(out, jobs):
    with (ARCHIVE/"scores.tsv").open() as f:
        ref = {(r["mode"], int(r["seed"]), r["half"], r["id"]): r for r in csv.DictReader(f, delimiter="\t")}
    tasks = []
    plan = load_plan()
    for mode, archive in (("heading", ROOT/"reference/rl-e25e"), ("noise", ARCHIVE)):
        for seed in SEEDS:
            policy = weights(archive/f"{mode}-{seed}.npz")
            for half in (False, True):
                for c in plan:
                    tasks.append((c, half, policy, ref[mode, seed, str(half), c["id"]]))
    with ThreadPoolExecutor(jobs) as pool:
        rows = list(pool.map(lambda args: measure(*args), tasks))
    out.mkdir(parents=True)
    table(out/"tracking.tsv", rows)
    print(len(rows), "cases", sum(r["clipped"] for r in rows), "clipped samples")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", default=24, type=int)
    a = ap.parse_args()
    if not new_run_target(a.out) or not 1 <= a.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    run(a.out, a.jobs)
