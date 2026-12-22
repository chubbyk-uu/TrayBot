"""给归档 F1 启用航向积分保护，逐拍核对两档步长的开发集和标称站立。"""
import argparse
import hashlib
from pathlib import Path

import numpy as np

from bc_eval import table, weights
from dagger import SEEDS
from e0 import ROOT, STAND, load_plan, new_run_target
from student import HIDDEN, INPUTS, SIZE, sample


def bounded_copy(source, dest):
    with np.load(source, allow_pickle=False) as model:
        params = dict(model)
    w = params["weights"]
    if w.shape != (SIZE+HIDDEN+1,) or w[-1] != 1:
        raise ValueError("源模型必须为未限幅的累计航向模型")
    w[-1] = 2
    with dest.open("xb") as f:
        np.savez(f, **params)


def run(out, jobs):
    out.mkdir(parents=True)
    results = []
    for seed in SEEDS:
        source = ROOT/f"reference/rl-e25f/noise-{seed}.npz"
        dest = out/f"bounded-{seed}.npz"
        bounded_copy(source, dest)
        before, after = weights(source), weights(dest)
        for half in (False, True):
            for stand in (False, True):
                plan = [STAND] if stand else load_plan()
                specs = [dict(c["spec"], half=half) for c in plan]
                old, x, _ = sample(specs, **before, stand=stand, jobs=jobs)
                new, y, _ = sample(specs, **after, stand=stand, jobs=jobs)
                if old != new or any(r["end"] != "time" for r in old):
                    raise RuntimeError(f"评分变化或未完赛 {seed} {half} {stand}")
                # Each decision contains the actual observation, history, heading and all four outputs.
                digest = hashlib.sha256(x).hexdigest()
                if digest != hashlib.sha256(y).hexdigest():
                    raise RuntimeError(f"逐拍数据变化 {seed} {half} {stand}")
                results.append(dict(seed=seed, half=half, stand=stand, trials=len(old),
                                    passed=sum(r["pass"] for r in old), decisions=sum(r["decisions"] for r in old),
                                    max_angle_rad=abs(x[:, :, INPUTS]).max()*.25, sha256=digest))
    table(out/"bounded.tsv", results)
    print(sum(r["trials"] for r in results), "pairs", sum(r["decisions"] for r in results), "identical decisions")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=24)
    a = ap.parse_args()
    if not new_run_target(a.out) or not 1 <= a.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    run(a.out, a.jobs)
