"""在固定的 48 场上，关闭探索后分解最终策略可获得的回报，核对训练目标与闭环评分。"""

import argparse
import csv
from pathlib import Path

import numpy as np
from bc_eval import table
from e0 import load_plan, new_run_target
from reward_b import GAMMA, RISK, split_rewards
from returns_v4 import discount
from v4 import ROOT, baseline, load, roll


def run(out):
    out.mkdir(parents=True)
    root = ROOT / "reference/rl-e4b"
    with (root / "test-400/scores.tsv").open() as f:
        ref = {(r["model"], r["half"], r["id"]): r for r in csv.DictReader(f, delimiter="\t")}
    results = []
    for name in ("dagger", "weak", "medium"):
        w = baseline() if name == "dagger" else load(root / name / "ppo-0400.npz")
        for half in (False, True):
            cases = [dict(c, spec=dict(c["spec"], half=half)) for c in load_plan()]
            b = roll(cases, w, np.random.default_rng(0), 0.0)
            rewards = split_rewards(b)
            for j, (case, r) in enumerate(zip(cases, b.rows, strict=True)):
                k = case["id"]
                row = ref[name, str(half), k]
                if any(
                    float(row[f]) != r[f]
                    for f in ("speed_mae", "stop_mae", "ball_rms_mm", "ball_peak_mm", "yaw_mae")
                ):
                    raise ValueError("与归档评分不符")
                n = r["decisions"]
                channels = rewards[j, :n]
                total = channels.sum(1)
                results.append(
                    dict(
                        model=name,
                        half=half,
                        id=k,
                        passed=r["pass"],
                        base_pass=row["base_pass"],
                        reward=total.sum(),
                        discounted=sum(discount(channels[:, i], g)[0] for i, g in enumerate((GAMMA, RISK))),
                        rest=total[:400].sum(),
                        launch=total[400:900].sum(),
                        track=total[900:1160].sum(),
                        drive=total[1160:2200].sum(),
                        brake=total[2200:3000].sum(),
                        stop=total[3000:].sum(),
                    )
                )
            del b
    table(out / "outcomes.tsv", results)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if not new_run_target(args.out):
        ap.error("需要 run/ 下的新目录")
    run(args.out)
