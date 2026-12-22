"""冻结后一次性复核。使用随机渐变指令、停留和回中，区别于训练的阶跃输入。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import numpy as np
from manual import check, fingerprint, frozen, measure, policies, run, write
from e6 import digest, read


def sticks(c):
    rng = np.random.default_rng(c["seed"])
    x = np.zeros((c["seconds"] * 100, 2))
    t = 125
    while t < len(x) - 600:
        ramp = int(rng.integers(6, 121))
        hold = int(rng.integers(30, 301))
        goal = rng.uniform(-1, 1, 2)
        if rng.random() < 0.15:
            goal[:] = 0
        if rng.random() < 0.25:
            goal[1] = 0
        x[t : t + ramp] = np.linspace(x[t - 1], goal, ramp + 1)[1:]
        x[t + ramp : t + ramp + hold] = goal
        t += ramp + hold
    return x * ([1.9, 2.0] if c["sport"] else [1.2, 0.6])


def validate(folder):
    out = folder / "unseen"
    out.mkdir()
    arms = {
        k: v for k, v in policies().items() if k in ("mpc21", "dagger", "ppo", "gate", "75000000-gated")
    }
    taken = {c["sha256"] for c in frozen()}
    for k in ("tune", "memory"):
        for j in range(3):
            taken.update(r["sha256"] for r in read(folder / k / f"rollout-{j}.tsv"))
        path = folder / k / "policy-2.npz"
        arms[k] = ("student", np.load(path)["weights"])
    plan = []
    for i in range(48):
        c = dict(id=f"curve-{i:02}", seed=83000000 + i, sport=i % 2 == 1, arena=False, seconds=36)
        key = fingerprint(sticks(c))
        check(key not in taken, "指令重复")
        taken.add(key)
        plan.append(dict(**c, sha256=key))
    write(out / "plan.tsv", plan)
    write(
        out / "models.tsv",
        [dict(name=k, sha256=digest(folder / k / "policy-2.npz")) for k in ("tune", "memory")],
    )

    def one(job):
        label, c = job
        cmd = sticks(c)
        m, x, _ = run(c, arms[label], False, cmd, enhanced=True)
        row = measure(c, label, False, m, x, cmd)
        if row["end"] != "time":
            np.savez_compressed(out / f"{label}-{c['id']}.npz", trace=x[-2000::5].astype("f"))
        return row

    with ThreadPoolExecutor(16) as ex:
        rows = list(ex.map(one, [(label, c) for c in plan for label in arms]))
    write(out / "scores.tsv", rows)
    print(len(rows))


if __name__ == "__main__":
    validate(Path(sys.argv[1]))
