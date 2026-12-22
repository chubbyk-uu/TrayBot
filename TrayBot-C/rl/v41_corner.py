"""飞智实录混合坡顶复现。只在诊断对照改变输入或路面，正式计分使用原实录。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, write
from manual import run
from v41_dual import arms
from v41_idle import stick


def analyze(out):
    out.mkdir()
    cmd = stick()[:3300]
    cases = {"arena": cmd, "flat": cmd}
    for k in (-0.02, -0.01, 0.01, 0.02):
        c = cmd.copy()
        c[2650:2700, 1] = np.clip(c[2650:2700, 1] + k, -0.6, 0.6)
        check(np.any(cmd != c), k)
        cases[f"turn{k}"] = c

    def trial(job):
        (name, policy, w), half, key = job
        c = {"id": key, "arena": key != "flat", "seed": 0, "sport": False}
        m, x, _ = run(c, (policy, w), half, cases[key], enhanced=True, diagnose=True)
        check(len(x) > 29000, (key, name, m["end"]))
        ball = np.linalg.norm(x[:, 2:4], axis=1) * 1000
        i = 29000 + np.argmax(ball[29000:])
        last = np.flatnonzero(x[:i, 30])
        region = x[29000:32000]
        left, right = (region[:, 31:33] == 0).sum(0)
        if key == "arena" or m["end"] != "time":
            np.savez_compressed(out / f"{name}-{int(half)}-{key}.npz", trace=region.astype("f"))
        return {
            "arm": name,
            "half": half,
            "case": key,
            "end": m["end"],
            "seconds": m["duration_s"],
            "peak": m["ball_peak_mm"],
            "local_mm": ball[i],
            "peak_end_ms": i + 1,
            "x": x[i, 10],
            "y": x[i, 11],
            "x29": x[28999, 10],
            "y29": x[28999, 11],
            "v": x[i, 6],
            "yaw": x[i, 7],
            "last_rest_ms": last[-1] + 1 if len(last) else 0,
            "max_rest": region[:, 30].max(),
            "invalid_ms": np.any(region[:, 28:30] == 0, axis=1).sum(),
            "left_ms": left,
            "right_ms": right,
            "left_N": x[i, 33],
            "right_N": x[i, 34],
            "lean_max": np.rad2deg(abs(region[:, 12]).max()),
        }

    with ThreadPoolExecutor(8) as pool:
        rows = list(
            pool.map(
                trial,
                [
                    (a, h, k)
                    for a in arms()
                    if a[0].startswith(("D1", "P1", "mpc"))
                    for h in [False, True]
                    for k in cases
                ],
            )
        )
    write(out / "corner.tsv", rows)
    print(len(rows), "cases", sum(r["end"] == "time" for r in rows), "finished")


if __name__ == "__main__":
    analyze(Path(sys.argv[1]))
