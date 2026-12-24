"""Frozen D (turn memory decay) and E on one observation history and actuator path."""

from pathlib import Path

import numpy as np
from e6 import check, read
from v75f_eval import ARCHIVE, D, E, compare, development, evaluate, frozen, neighbors

TURN = 99 | 256
FUSION = 867 | 1024
RAPID = FUSION | 2048

SCALE = 1.5


def pack(low=0, high=1, *, scale=0.0):
    check(0 <= scale <= 2, "correction scale")
    check(0 <= low <= high <= 1, "fusion range")
    _, d = frozen(D)
    _, e = frozen(E)
    np.testing.assert_array_equal(d[:-2048], e[:-30660])
    return np.concatenate([e, d[-2048:], np.array([low, high, scale], "f")])


def run(out, w, suite="dev", flags=FUSION):
    out.mkdir(exist_ok=True)
    reference = [read(ARCHIVE / "f0" / f"{suite}-{tag}.tsv") for tag in ("D", "E")]
    plan = {"dev": development, "near": neighbors}[suite]()
    rows = list(evaluate(plan, flags, w, out if suite == "dev" else None))
    compare(out, suite, *reference, rows)


if __name__ == "__main__":
    from argparse import ArgumentParser

    cli = ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("suites", nargs="+", choices=["dev", "near"])
    cli.add_argument("--scale", type=float, default=0.0)
    cli.add_argument("--turn", action="store_true")
    args = cli.parse_args()
    for suite in args.suites:
        run(args.out, pack(scale=args.scale), suite, RAPID if args.turn else FUSION)
