"""固定相同的 16 场输入，比较串行与多线程采样的结果和吞吐量。"""
import argparse
from pathlib import Path
import time

import numpy as np

from batch import Batch, native


def benchmark(jobs):
    kinds = ("route", "step", "groove", "pit", "flat", "downhill", "uphill", "wave")
    cases = [dict(kind=kind, seed=i, speed=1.6, mm=15., grade=16.)
             for i, kind in enumerate(kinds * 2)]
    weights = np.zeros(native.parameters, np.float32)
    first = None
    for n in (1, jobs):
        start = time.monotonic()
        batch = Batch(cases, weights, jobs=n)
        elapsed = time.monotonic() - start
        batch.validate()
        if first is None:
            first = batch
        else:
            if first.metrics != batch.metrics:
                raise RuntimeError("串行和并行指标不一致")
            for name in ("obs", "mean", "raw", "delta", "cost"):
                np.testing.assert_array_equal(getattr(first, name), getattr(batch, name))
        print(f"{n} 线程，仿真 {batch.duration:.3f} s，耗时 {elapsed:.3f} s，"
              f"合计 {batch.duration / elapsed:.2f} 倍实时")
    print("两次采样的全部指标和样本一致")


def benchmark_c(path):
    from batch_c import PolicyC, Sample, curriculum
    policy = PolicyC.load(path)
    cases = curriculum(20261223, 24, 24)
    noise = np.random.default_rng(1173).standard_normal((24, 7*policy.hz, 4), dtype=np.float32)*.15
    Sample(cases[:3], policy, jobs=3, short=True).validate()
    reference = None
    runs = {n: [] for n in (8, 12, 16, 20, 24)}
    for order in [list(runs), list(runs)[::-1], [16, 24, 12, 8, 20]]:
        for n in order:
            start = time.monotonic()
            b = Sample(cases, policy, jobs=n, noise=noise, short=True)
            elapsed = time.monotonic()-start
            b.validate()
            if reference is None:
                reference = b
            elif b.metrics != reference.metrics or not np.array_equal(b._data, reference._data):
                raise RuntimeError(f"{n} 个线程的指标或采样数据与首轮不同")
            runs[n].append(elapsed)
    for n, times in runs.items():
        elapsed = np.median(times)
        print(f"{n} 线程，24 局耗时中位数 {elapsed:.3f} s，合计 {reference.duration/elapsed:.2f} 倍实时")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=12)
    parser.add_argument("--actor", type=Path, help="用指定的 V3-C 权重比较 8 至 24 个线程")
    args = parser.parse_args()
    if args.actor:
        benchmark_c(args.actor)
    else:
        benchmark(args.jobs)
