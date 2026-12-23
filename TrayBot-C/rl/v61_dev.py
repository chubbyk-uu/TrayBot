"""固定每百批复测，最后一批按开发通过数中位数冻结。"""

from pathlib import Path
import sys
import time
import shutil
from statistics import mean
import numpy as np
from e6 import check, digest, read, write, FIELDS, batch
from v5 import batches, manifest
from v6_pool import cases
from v61 import run
from v61_net import Actor
from v61_train import SEEDS, BUDGET

DEV = 124000000


def evaluate(plan, hz, w, key, folder):
    rows = []
    for group in batches(plan):
        if w is None:
            result, x, _ = batch(group, "mpc21")
        else:
            b = run(group, hz, w, record=True)
            result, x = b.rows, b.trace
        for i, r in enumerate(result):
            lev = dict(**key, **{k: r[k] for k in FIELDS})
            if r["end"] != "time":
                n = r["counts"]["physics"]
                np.savez_compressed(
                    folder / f"{key['arm']}-{key['seed']}-{key['step']}-{r['id'].split('/')[-1]}.npz",
                    trace=x[i, max(0, n - 1000) : n, :22].astype("f"),
                )
            rows.append(lev)
    done = [r for r in rows if r["end"] == "time"]
    summary = dict(
        **key,
        passed=sum(r["pass"] for r in rows),
        finished=len(done),
        **{
            k: mean(r[k] for r in done)
            for k in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae")
        },
    )
    return summary, rows


def ready(path):
    start = time.monotonic()
    while not path.exists():
        check(time.monotonic() - start < 5400, "缺少训练结果 " + str(path))
        time.sleep(8)


def dev(root, screen):
    out = root / ("screen" if screen else "freeze")
    out.mkdir()
    failure = out / "failures"
    failure.mkdir()
    plan = cases(DEV, 48)
    manifest(out / "dev.jsonl", plan)
    summary, rows, updates = [], [], []

    def add(arm, hz, seed, step, w):
        key = dict(arm=arm, hz=hz, seed=seed, step=step)
        report, data = evaluate(plan, hz, w, key, failure)
        check(len(data) == 48, "缺少结果")
        rows.extend(data)
        summary.append(report)
        print(
            arm,
            hz,
            seed,
            step,
            report["passed"],
            report["finished"],
            round(report["ball_rms_mm"], 3),
            flush=True,
        )

    if screen:
        add("pd50", 50, 0, 0, Actor(50).flat())
        for k in ("l2", "free"):
            d = root / f"50-122500000-{k}"
            updates.extend(read(d / "updates.tsv"))
            add(k, 50, 122500000, 16, np.load(d / "policy-16.npy"))
    else:
        add("mpc21", 100, 0, 0, None)
        for hz in (50, 100):
            add(f"pd{hz}", hz, 0, 0, Actor(hz).flat())
        for seed in SEEDS:
            for step in range(100, BUDGET + 1, 100):
                for hz in (50, 100):
                    d = root / f"{hz}-{seed}-free"
                    w = d / f"policy-{step}.npy"
                    ready(w)
                    add(f"rl{hz}", hz, seed, step, np.load(w))
                    if step == BUDGET:
                        ready(d / "updates.tsv")
                        records = read(d / "updates.tsv")
                        check(len(records) == BUDGET, "训练批数")
                        updates.extend(records)
                        shutil.copyfile(w, out / f"rl{hz}-{seed}.npy")
        selected = []
        for hz in (50, 100):
            rank = sorted(
                [r for r in summary if r["step"] == BUDGET and r["hz"] == hz],
                key=lambda r: (r["passed"], r["seed"]),
            )
            check(len(rank) == 3, "种子数")
            r = rank[1]
            w = out / f"rl{hz}-{r['seed']}.npy"
            selected.append(dict(arm=r["arm"], hz=hz, file=w.name, sha256=digest(w)))
        write(out / "frozen.tsv", selected)
    write(out / "updates.tsv", updates)
    write(out / "dev.tsv", rows)
    write(out / "summary.tsv", summary)


if __name__ == "__main__":
    dev(Path(sys.argv[1]), sys.argv[2] == "screen")
