"""只验证手柄输入链和评分对齐，不选择模型或给训练提供动作。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from manual import commands, frozen
from test_v76pure import compare
from v41_idle import stick
from v76pure_audit import table


def main(out):
    policy = np.load("reference/rl-v76/r-flat/ema.npy")
    specs = [(case["id"], commands(case), case["sport"]) for case in frozen()]
    specs.append(("flydigi", stick(), False))
    # Synthetic key presses, held turns, sign changes and disconnect.
    keys = np.zeros((1000, 2))
    keys[51:173] = [1, 0]
    keys[173:382] = [1, 1]
    keys[382:560] = [0, -1]
    keys[573:640] = [-1, 0]
    keys[640:716] = [-1, -1]
    jobs = [(name, c, sport, half, None) for name, c, sport in specs for half in (False, True)]
    jobs.extend(
        ("keyboard", keys * ([1.9, 2.0] if sport else [1.2, 0.6]), sport, h, keys)
        for sport in (False, True)
        for h in (False, True)
    )

    def run(job):
        name, cmd, sport, h, axes = job
        return {
            "source": name,
            "planned_ms": len(cmd) * 10,
            **compare(policy, cmd, sport, h, axes=axes),
        }

    with ThreadPoolExecutor(6) as executor:
        result = list(executor.map(run, jobs))
    table(out, result)
    print(
        len(result),
        "traces",
        sum(a["windows"] for a in result),
        "complete windows",
        sum(a["midchanges"] for a in result),
        "mid-hold changes",
        sum(a["end"] != "time" for a in result),
        "early terminations",
    )


if __name__ == "__main__":
    main(Path(sys.argv[1]))
