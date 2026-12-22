"""V4.1 配对试训。使用与 E4-B 相同的训练池，从三个冻结学生分别起步。"""

import sys
import json
import time
from pathlib import Path

import numpy as np
import torch
from torch.nn.functional import smooth_l1_loss

from e6 import check, write, digest
from pool_b import course
from ppo_v4 import Agent
from v4 import load, roll
from v41_sanity import SIGMA
from value_v4 import setup


class JointAgent(Agent):
    def critic_loss(self, prediction, target):
        err = prediction - target
        return (
            smooth_l1_loss(err[:, 0], torch.zeros_like(err[:, 0]), beta=0.5)
            + err[:, 1].square().mean() / 25
        )

    @torch.no_grad()
    def targets(self, b):
        s, old, u, ref, _, target, reward = super().targets(b)
        v = torch.cat([self.value(q) for q in s.split(8192)])
        task, risk = (target - v).unbind(1)
        self.risk_std = float(risk.std())
        self.task_std = float(task.std())
        advantage = (task - task.mean()) / task.std().clamp(min=1e-6) + (risk - risk.mean()) / 5.0
        return s, old, u, ref, advantage, target, reward


def run(out, paths):
    setup()
    out.mkdir()
    start = time.monotonic()
    agents = []
    for i, path in enumerate(paths):
        a = JointAgent(load(path), 0.75, revised=True, sigma=SIGMA, seed=89001000 + i)
        a.opt.param_groups[0]["lr"] = 5e-6
        agents.append(a)
    write(out / "models.tsv", [dict(arm=i, sha256=digest(p)) for i, p in enumerate(paths)])
    pool = course("btrain", 17)[1:]
    (out / "cases.jsonl").write_text(
        "".join(json.dumps(dict(group=cases, cut=ends)) + "\n" for cases, ends in pool)
    )
    rows = []
    for step, (cases, ends) in enumerate(pool, 1):
        for j, a in enumerate(agents):
            seed = 89010000 + 1000 * j + step
            b = roll(cases, a.w, np.random.default_rng(seed), SIGMA, ends=ends, jobs=20, record=True)
            for k, r in enumerate(b.rows):
                if r["end"] not in ("time", "running") and not (out / f"first-{j}.npz").exists():
                    ms = round(r["duration_s"] * 1000)
                    np.savez_compressed(
                        out / f"first-{j}.npz",
                        step=step,
                        index=k,
                        weights=a.w,
                        trace=b.trace[k, max(0, ms - 1500) : ms],
                    )
            result = a.update(b)
            check(result["kl"] <= 0.020001 and np.isfinite(result["value_loss"]), "PPO update")
            rows.append(
                dict(
                    step=step,
                    arm=j,
                    seed=seed,
                    task_std=a.task_std,
                    risk_std=a.risk_std,
                    **result,
                    elapsed=time.monotonic() - start,
                )
            )
            if step in (8, 16):
                np.savez(out / f"ppo-{step}-{j}.npz", weights=a.w, hz=200, ema=True)
    write(out / "updates.tsv", rows)
    print(len(rows), time.monotonic() - start)


if __name__ == "__main__":
    run(Path(sys.argv[1]), [Path(p) for p in sys.argv[2:]])
