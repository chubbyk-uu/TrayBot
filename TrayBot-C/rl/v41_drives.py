"""同一组连续驾驶、静止和重新起步。保留提前终止的轨迹。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, read, write
from manual import commands, fingerprint, frozen, measure, run
from v41_dual import HOME, arms
from v41_idle import measure as rest
from v41_idle import stick
from v41_restart import sequence


def one(job):
    out, c, cmd, half, (arm, policy, w) = job
    m, x, _ = run(c, (policy, w), half, cmd, enhanced=True)
    row = measure(c, arm, half, m, x, cmd)
    windows = []
    if row["end"] == "time":
        times = range(18000, 50001, 16000) if c["id"].startswith("restart") else [len(x)]
        for t in times:
            for n in (4000, 24000):
                if t >= n and not np.any(x[t - n : t, 8:10]):
                    windows.append(dict(case=c["id"], arm=arm, half=half, t=t, n=n, **rest(x[t - n : t])))
    else:
        np.savez_compressed(out / f"{c['id']}-{arm}-{int(half)}.npz", trace=x[-2000:].astype("f"))
    if row["issues"] or c["id"] == "pad":
        i = np.argmax(np.linalg.norm(x[:, 2:4], axis=1))
        np.savez_compressed(
            out / f"peak-{c['id']}-{arm}-{int(half)}.npz",
            index=i,
            trace=x[max(0, i - 500) : i + 500].astype("f"),
        )
    return row, windows


def evaluate(out, plan):
    out.mkdir()
    models = list(arms())
    jobs = [(out, c, cmd, h, a) for h in (False, True) for c, cmd in plan for a in models]
    with ThreadPoolExecutor(12) as pool:
        data = list(pool.map(one, jobs))
    rows = [v for v, _ in data]
    write(out / "drive.tsv", rows)
    write(out / "windows.tsv", [w for _, ws in data for w in ws])
    print(len(rows), "runs", sum(r["end"] == "time" for r in rows), "finished")
    return rows


def old(rows):
    index = {(r["case"], r["arm"], r["half"]): r for r in rows}
    for folder, tag, offset in [("final", "D", 3), ("ppo-dev", "P", 0), ("ppo-half", "P", 0)]:
        n = 0
        for r in read(HOME / folder / "drive.tsv"):
            if r["arm"] not in {f"m{i + offset}" for i in range(3)}:
                continue
            a = tag + str(int(r["arm"][1:]) - offset + 1)
            v = index[r["case"], a, r["half"] == "True"]
            for k in ("end", "passed", "issues", "peak", "ball", "stop", "speed", "yaw"):
                check(str(v[k] if v[k] is not None else "") == r[k], (folder, a, r["case"], k, v[k], r[k]))
            n += 1
        check(n == (144 if offset else 72), folder)


if __name__ == "__main__":
    z = Path(sys.argv[1])
    if sys.argv[2] == "manual":
        plan = [(c, commands(c)) for c in frozen()]
        plan.append(({"id": "pad", "seed": 0, "arena": True, "sport": False}, stick()))
        old(evaluate(z / "manual", plan))
    else:
        from manual_check import sticks
        from v41_unseen import restarts

        plan = []
        for c in restarts(z):
            cmd = sequence(c["seed"], c["sport"]) if c["id"].startswith("restart") else sticks(c)
            check(fingerprint(cmd) == c["sha256"], "指令发生变化")
            plan.append((c, cmd))
        evaluate(z / "restart", plan)
