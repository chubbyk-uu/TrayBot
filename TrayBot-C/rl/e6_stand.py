"""复测 E6 零指令站立，分开记录纵向净位移与往复运动。"""

import argparse
from pathlib import Path

import numpy as np

from e6 import REF, batch, check, read, write
from e6_special import continuous


def measure(arm, case, archived):
    rows, traces, _ = batch([case], arm, jobs=1, repeats=8)
    r = rows[0]
    check(r["end"] == "time" and r["counts"]["physics"] == 128000, arm)
    x = traces[0]
    check(not x[:, 15:17].any(), f"{arm} 站立指令非零")
    positions = x[15999::16000, 11]
    if arm in ("mpc21", "dagger", "ppo"):
        expected = [float(row["x"]) for row in archived if row["arm"] == arm and row["id"] == case["id"]]
        np.testing.assert_allclose(positions, expected, atol=1e-9, rtol=0)

    # The first two cycles remain in total displacement. Compare the last six separately.
    v = x[32000:, 1] * 1000
    increments = np.diff(positions[1:]) * 1000
    return dict(
        arm=arm,
        seed=case["spec"]["seed"],
        duration_s=r["duration_s"],
        x16_mm=positions[0] * 1000,
        x32_mm=positions[1] * 1000,
        x128_mm=positions[-1] * 1000,
        mean_forward_mm_s=v.mean(),
        mean_abs_forward_mm_s=abs(v).mean(),
        forward_fraction=(v > 0).mean(),
        min_interval_mm=increments.min(),
        max_interval_mm=increments.max(),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    out = parser.parse_args().out
    check(not out.exists(), "请指定新的输出文件")
    case = next(c for c in continuous() if c["spec"].get("test") == "stand")
    archived = read(REF / "rl-e6/special/cycles.tsv")
    arms = ("mpc21", "bc", "seed1", "dagger", "seed3", "ppo")
    write(out, [measure(a, case, archived) for a in arms])
