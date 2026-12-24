"""Frozen D (turn memory decay) and E on one observation history and actuator path."""

from pathlib import Path
import sys

import numpy as np
from e6 import check, read
from v75f_eval import ARCHIVE, D, E, compare, development, evaluate, frozen, neighbors

TURN = 99 | 256
FUSION = 867 | 1024


def pack(low=0, high=1):
    check(0 <= low <= high <= 1, "fusion range")
    _, d = frozen(D)
    _, e = frozen(E)
    np.testing.assert_array_equal(d[:-2048], e[:-30660])
    return np.concatenate([e, d[-2048:], np.array([low, high], "f")])


def run(out, w, suite="dev", flags=FUSION):
    out.mkdir(exist_ok=True)
    reference = [read(ARCHIVE / "f0" / f"{suite}-{tag}.tsv") for tag in ("D", "E")]
    plan = {"dev": development, "near": neighbors}[suite]()
    rows = list(evaluate(plan, flags, w, out if suite == "dev" else None))
    compare(out, suite, *reference, rows)


if __name__ == "__main__":
    for suite in sys.argv[2:]:
        run(Path(sys.argv[1]), pack(), suite)
