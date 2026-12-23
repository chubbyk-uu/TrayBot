"""从训练目录归档曲线、逐场结果、首个失败片段及可独立复测的权重。"""

from pathlib import Path
import sys
import shutil
import numpy as np
from e6 import read, write, digest, check
from v41_dual_report import compress


def archive(folder, models, evaluation):
    folder.mkdir(parents=True)
    steps = []
    for path in models:
        f = path.parent / "updates.tsv"
        logs = read(f)
        last = logs[-1]
        count = int(last["batch"])
        n = sum(int(q["steps"]) for q in logs) if "steps" in last else count * 3072
        check(path.name == f"actor-{count}.npy", path)
        check(np.isfinite(np.load(path)).all(), path)
        name = path.parent.name
        steps.append(
            dict(
                stage=name,
                seed=last["seed"],
                updates=count,
                steps=n,
                seconds=last["seconds"],
                sha256=digest(path),
            )
        )
        compress(f, folder / (name + ".tsv.gz"))
        for src in ("failure.npz", "screen.tsv", "terrain.jsonl"):
            other = f.parent / src
            if other.exists():
                shutil.copyfile(other, folder / (name + "-" + src))
    write(folder / "cost.tsv", steps)
    shutil.copyfile(models[-1], folder / "actor.npy")
    for src in ("drive.tsv", "road.tsv", "park.tsv", "stand.tsv", "plan.jsonl"):
        compress(evaluation / src, folder / (src + ".gz"))
    for src in ("pad.npz", "idle-0.npz"):
        shutil.copyfile(evaluation / src, folder / src)
    print(len(steps), sum(r["steps"] for r in steps), round(sum(float(r["seconds"]) for r in steps), 1))


if __name__ == "__main__":
    dest, evaluation, *models = map(Path, sys.argv[1:])
    archive(dest, models, evaluation)
