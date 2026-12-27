"""保留纵向指令，改变转向与加速的相对时机。只做事后开发复核。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from v8_archive import save
from v8_baseline import tray_weights
from v8_pad import REF, compare
from v8_stop import parent
from v76tray import frozen_chassis
from v76tray_eval import cases


def shifted(cmd, ms):
    if ms % 10 or not 0 < abs(ms) < 10 * len(cmd):
        raise ValueError("expected a nonzero offset in 10 ms steps")
    result = cmd.copy()
    # Do not wrap around or discard any steering request.
    n = abs(ms) // 10
    head, tail = (slice(n, None), slice(None, -n)) if ms > 0 else (slice(None, -n), slice(n, None))
    result[:, 1] = 0
    result[head, 1] = cmd[tail, 1]
    np.testing.assert_array_equal(np.sort(result[:, 1]), np.sort(cmd[:, 1]))
    return result


def run(out, weights):
    name, spec, cmd = next(c for c in cases() if c[0] == "manual/pad-arena")
    pairs = [(p.stem, parent(8050), np.load(p)) for p in weights]
    if not weights:
        pairs = [
            ("mpc21", None, None),
            ("v76-ppo", frozen_chassis(), tray_weights()[2]),
            ("ema-1500", parent(8050), np.load(REF / "run/checks/1500.npy")),
            ("ema-1700", parent(8050), np.load(REF / "pad/ema-1700.npy")),
        ]
    jobs = []
    for ms in [-200, -100, -50, 50, 100, 200]:
        case = (name, dict(spec, id=f"yaw{ms:+d}ms"), shifted(cmd, ms))
        jobs.extend((*pair, case, half) for pair in pairs for half in [False, True])
    with ThreadPoolExecutor(12) as pool:
        rows = list(pool.map(compare, jobs))
    save(out, rows)
    for arm, _, _ in pairs:
        for half in [False, True]:
            group = [r for r in rows if r["arm"] == arm and r["half"] == half]
            print(
                arm, half, sum(r["end"] == "time" for r in group), sum(r["passed"] for r in group)
            )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("weights", nargs="*", type=Path)
    args = p.parse_args()
    run(args.out, args.weights)
