"""测量单核同步 MPC。仅计控制器调用，排除物理、场地装配、记录和 Python。"""
import argparse
import os
from collections import defaultdict
from pathlib import Path

import numpy as np

from drive_suite import development, trace
from v8_archive import save

MASKS = (0, 1, 2, 4, 8, 16, 32, 64)
INPUTS = {"response/standard", "response/sport", "roll/bank_flip/1--1-15-0.38-straight-+1"}


def windows(a):
    outer = a["t_us"] % 10000 == 0
    if not (a["update_us"] > 0).all():
        raise ValueError("控制周期计时缺失")
    yield "outer", a["update_us"][outer]
    yield "inner", a["update_us"][~outer]
    solved = outer & (a["solve_us"] > 0)
    yield "solver", a["solve_us"][solved]


def run(cpu):
    os.sched_setaffinity(0, {cpu})
    tests = [x for x in development() if x["id"] in INPUTS]
    assert len(tests) == len(INPUTS)
    trace(tests[0], False, False, audit=True)
    samples = defaultdict(list)
    # Invert the order on the second run to reduce clock / cache bias.
    for order in (MASKS, reversed(MASKS)):
        for mask in order:
            for case in tests:
                _, _, a = trace(case, False, False, audit=True, v22=mask)
                for name, x in windows(a):
                    samples[mask, name].append(x)
    for (mask, name), values in samples.items():
        x = np.concatenate(values)
        yield dict(mask=mask, section=name, cpu=cpu, ticks=len(x),
                   p50_us=np.median(x), p99_us=np.percentile(x, 99), max_us=x.max())


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--cpu", type=int, default=0)
    args = p.parse_args()
    save(args.out, list(run(args.cpu)))
