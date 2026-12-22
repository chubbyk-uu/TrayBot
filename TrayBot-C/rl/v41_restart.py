"""冻结后的新指令测试。每局三次停车，两次重新起步。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from e6 import write, check, digest
from v4 import load
from v41_idle import HOME, measure
from manual import run, fingerprint, frozen


def sequence(seed, sport):
    rng = np.random.default_rng(seed)
    cmd = np.zeros((5000, 2))
    for i in range(3):
        start = 200 + 1600 * i
        for _ in range(3):
            dur = int(rng.integers(100, 220))
            cmd[start : start + dur] = rng.uniform(-1, 1, 2)
            start += dur
    return cmd * ([1.9, 2.0] if sport else [1.2, 0.6])


def one(job):
    c, name, path = job
    cmd = sequence(c["seed"], c["sport"])
    check(fingerprint(cmd) == c["sha256"], "command changed")
    m, x, _ = run(c, (name, load(path)), False, cmd, enhanced=True)
    row = dict(
        case=c["id"],
        arm=path.stem,
        policy=name,
        sport=c["sport"],
        end=m["end"],
        seconds=m["duration_s"],
        peak=m["ball_peak_mm"],
        speed=np.mean(abs(x[:, 6] - x[:, 8])),
        yaw=np.mean(abs(x[:, 7] - x[:, 9])),
    )
    windows = []
    if m["end"] == "time":
        for i in range(3):
            t = 18000 + i * 16000
            part = x[t - 4000 : t]
            check(not np.any(part[:, 8:10]), "moving window")
            windows.append(
                dict(
                    case=c["id"],
                    arm=path.stem,
                    policy=name,
                    sport=c["sport"],
                    stop=i + 1,
                    **measure(part),
                )
            )
    return row, windows


def validate(out):
    out.mkdir()
    plan = []
    known = {c["sha256"] for c in frozen()}
    for seed in range(91570000, 91570024):
        sport = bool(seed % 2)
        sha = fingerprint(sequence(seed, sport))
        check(sha not in known, "duplicate")
        known.add(sha)
        plan.append(dict(id=f"restart-{seed}", arena=False, sport=sport, seed=seed, sha256=sha))
    paths = [HOME / f"start/start-{j}.npz" for j in (3, 4, 5)]
    write(out / "plan.tsv", plan)
    write(out / "models.tsv", [dict(arm=p.stem, sha256=digest(p)) for p in paths])
    jobs = [(c, name, p) for c in plan for p in paths for name in ("student", "student-quiet")]
    with ThreadPoolExecutor(18) as pool:
        rows = list(pool.map(one, jobs))
    write(out / "results.tsv", [r for r, _ in rows])
    write(out / "windows.tsv", [v for _, ws in rows for v in ws])
    print(len(rows), "runs", sum(len(ws) for _, ws in rows), "windows")


if __name__ == "__main__":
    validate(Path(sys.argv[1]))
