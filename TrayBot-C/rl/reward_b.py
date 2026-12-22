"""E4-B 的奖励与冻结策略反事实对照。保留 E4 的时间和终止语义。"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from bc_eval import table
from e0 import load_plan, new_run_target
from returns_v4 import discount, end_bonus, rewards as old_rewards
from student import CHANNELS, HISTORY, ROOT, native
from v4 import Batch, baseline

GAMMA = 0.99975
RISK = 0.995


def rewards(b):
    # Errors integrated by the simulator in SI units. Preserve the causal S-curve.
    dt, speed, late, yaw, ball, edge, vel, lean, path, work, change, stop, peak = np.moveaxis(b.cost, -1, 0)
    frame = b.states[:, :-1, HISTORY - CHANNELS : HISTORY]
    # Only charge holding effort after 300 ms of zero command (also at initial rest).
    # Avoid gating the penalty on a velocity the policy could manipulate.
    moving = np.abs(frame[:, :, 34]) > 1e-7
    recent = moving.cumsum(axis=1)
    recent[:, 60:] -= recent[:, :-60].copy()
    idle = recent == 0
    total = (
        (6 + 36 * idle) * speed
        + 22 * late
        + 3 * yaw
        + ball / 0.025**2
        + 3 * edge / 0.05**2
        + 0.12 * vel / 0.5**2
        + 0.25 * lean / 0.25**2
        + idle * (0.4 * lean / 0.01**2 + 0.5 * np.square(frame[:, :, 26:28] * 8 / 0.1).mean(-1) * dt)
        + 5 * path
        + 0.001 * work
        + 2 * change
        + 48 * stop
    )
    rate = total / np.maximum(dt, 1e-8)
    # Worst discounted running loss <= 40, with a separate peak cost and -50 terminal.
    r = -0.09 * dt * rate / (1 + rate / 40) - 5 * peak

    for i, row in enumerate(b.rows):
        n = row["decisions"]
        if n < 1 or abs(float(dt[i, :n].sum(dtype=float)) - row["duration_s"]) > 1e-5:
            raise ValueError("奖励时长错误")
        r[i, n - 1] += end_bonus(row)
    return r


def run(out):
    out.mkdir(parents=True)
    cases = load_plan()
    inputs = json.dumps([c["spec"] for c in cases])
    rows = []
    for name, bias in [("dagger", 0.0), ("teacher", 0.0), ("minus", -0.09), ("plus", 0.09)]:
        data, x, t = native.reward_probe(str(ROOT), inputs, baseline(), len(cases), name == "teacher", bias)
        b = Batch(json.loads(data), x, t)
        if bias == 0:
            file = "rl-e25g/recovery.tsv" if name == "teacher" else "rl-e25g/scores.tsv"
            with (ROOT / "reference" / file).open() as f:
                ref = {
                    a["id"]: a
                    for a in csv.DictReader(f, delimiter="\t")
                    if a["half"] == "False"
                    and (a.get("model") == "clip200" if name == "teacher" else a["seed"] == "1249002")
                }
        old = old_rewards(b)
        r = rewards(b)
        for j, (case, row) in enumerate(zip(cases, b.rows, strict=True)):
            k = case["id"]
            metrics = {q: row[q] for q in ("speed_mae", "stop_mae", "ball_rms_mm", "ball_peak_mm", "yaw_mae")}
            if not bias:
                assert all(v == float(ref[k][q]) for q, v in metrics.items()), (name, k)
            rows.append(
                dict(
                    model=name,
                    id=k,
                    end=row["end"],
                    passed=row["pass"],
                    old=old[j].sum(),
                    total=r[j].sum(),
                    discounted=discount(r[j], GAMMA)[0],
                    start=r[j, :900].sum(),
                    track=r[j, 900:1160].sum(),
                    recovery=r[j, 1000:1160].sum(),
                    stop=r[j, 3000:].sum(),
                    **metrics,
                )
            )
        del b, x
    table(out / "sanity.tsv", rows)
    for name in ("dagger", "teacher", "minus", "plus"):
        g = [r for r in rows if r["model"] == name]
        hard = [r for r in g if r["id"] in ("local/03", "local/04", "mixed/11", "mixed/12")]
        print(
            name,
            *[
                round(float(np.mean([r[k] for r in g])), 5)
                for k in ("old", "total", "discounted", "start", "track", "stop", "stop_mae")
            ],
            "hard",
            *[round(float(np.mean([r[k] for r in hard])), 5) for k in ("total", "track", "recovery")],
        )
    assert discount(np.full(3200, -0.005 * 0.09 * 40), GAMMA)[0] - 5 * 0.25 > -50


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.out)


def split_rewards(b):
    """完成奖保留在任务通道，失败扣分只进风险通道。"""
    task = rewards(b)
    risk = np.zeros_like(task)
    for i, row in enumerate(b.rows):
        if row["end"] not in ("running", "time"):
            risk[i, row["decisions"] - 1] = end_bonus(row)
    return np.stack((task - risk, risk), axis=-1)


def advantage(r, v, cut, lam=0.99):
    if v.shape != (len(r) + 1, 2) or r.shape[1:] != (2,):
        raise ValueError("价值与奖励通道不一致")
    channels = []
    for i, gamma in enumerate((GAMMA, RISK)):
        error = r[:, i] + gamma * v[1:, i] - v[:-1, i]
        if not cut:
            error[-1] = r[-1, i] - v[-2, i]
        channels.append(discount(error, gamma * lam))
    a = np.stack(channels, axis=-1)
    return a.sum(-1), v[:-1] + a
