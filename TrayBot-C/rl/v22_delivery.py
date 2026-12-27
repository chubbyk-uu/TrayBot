"""快速组中连续冲击的原始解、限幅与首步预测。用相同信号选拍，按各自轨迹统计。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from drive_audit import validate
from drive_suite import trace
from drive_v22 import jobs
from v8_archive import save


def measure(job):
    (s, r), v22 = job
    half = r["dt"] == "0.5"
    end, d, a = trace(s, half, False, audit=True, v22=v22)
    if not v22:
        validate(r, end, d)
    n = 20 if half else 10
    i = np.arange(1, len(a["t_us"][::5]))
    j = 5*i
    ok = a["qp_status"][j] == 2
    if not np.array_equal(a["qp_sample"][j[ok]], (i[ok]-1)*10000):
        raise ValueError("unexpected solver clock")
    turn = ok & (abs(a["gx"][j-5]) > .3)
    err = a["qp_near_y"][j[turn]] - d["by"][i[turn]*n-1]
    u = a["qp_delta_r"][j]
    active = ok & (a["qp_blend"][j] == 1) & (abs(d["raw_v"][i*n]) > 0)
    prior = a["corr_r"][j-5]
    clipped = u.clip(-.16, .16)
    applied = prior + (clipped-prior).clip(-.02, .02)
    np.testing.assert_allclose(a["corr_r"][j[active]], applied[active], atol=1e-10)
    return dict(name=r["name"], dt=r["dt"], v22=v22, end=end,
                peak_mm=1000*np.hypot(d["bx"], d["by"]).max(),
                moving=turn.sum(), near_mm=1000*abs(err).mean() if err.size else "",
                full=active.sum(), clip_ticks=np.sum(active & (abs(u) > .16)),
                slew_ticks=np.sum(active & (abs(clipped-prior) > .0200000001)),
                fast_ticks=a["fast"].sum(), max_raw=abs(u[ok]).max())


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=12)
    args = p.parse_args()
    tasks = [(job, m) for job in jobs(["quick"], []) if job[0]["group"] == "roll" for m in (0, 1, 2)]
    with ThreadPoolExecutor(args.workers) as pool:
        save(args.output, list(pool.map(measure, tasks)))
