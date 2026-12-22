"""高层训练的双通道回报。只依赖已记录的物理量，不改变原生判定。"""

import numpy as np
from scipy.signal import lfilter
from e6 import check

GAMMA = (0.9995, 0.99)
SCALE = (2.0, 10.0)


def rewards(b):
    a = b.data
    dt, err, late, yaw, ball, edge, vel, lean, path, work, change, stop, peak = a[:, :, 100:113].transpose(
        2, 0, 1
    )
    check(b.hz == 100 and np.array_equal(dt > 0, b.valid), "时长与决策不同步")
    # Attenuate step transients for 0.8 s, without forgiving steady underspeed.
    cmd = a[:, :, 34] * 3
    jump = abs(np.diff(cmd, axis=1, prepend=0)) > 0.02
    ramp = lfilter([1], [1, -0.96], jump, axis=1).clip(0, 1).astype("f")
    idle = abs(cmd) < 1e-6
    before = idle & (np.cumsum(~idle, axis=1) == 0)
    drift = before * a[:, :, 113]
    pref = (a[:, :, 97:100] ** 2).sum(-1)
    rate = (
        (6 * err + 22 * late) * (1 - 0.90 * ramp)
        + 3 * yaw
        + ball / 0.025**2
        + 3 * edge / 0.05**2
        + 0.12 * vel / 0.5**2
        + 0.25 * lean / 0.25**2
        + 5 * path
        + 0.001 * work
        + 2 * change
        + 48 * stop
        + 36 * idle * err
    ) / np.maximum(dt, 1e-7)
    rate += 8 * drift + (0.06 + 1.5 * idle) * pref
    peak_increase = np.diff(np.maximum.accumulate(peak, axis=1), axis=1, prepend=np.float32(0.0))
    task = -0.055 * dt * np.minimum(rate, 40) - 5 * peak_increase
    risk = np.zeros_like(task)
    for i, row in enumerate(b.rows):
        t = row["decisions"] - 1
        check(t >= 0 and abs(dt[i].sum(dtype=float) - row["duration_s"]) < 0.0001, "无效时长")
        if row["end"] != "time":
            risk[i, t] = -50.0
        elif "road" in row and not (row["road"]["covered"] and row["road"]["on_target"]):
            task[i, t] -= 3
    return np.stack([task, risk], -1)


def discount(x, gamma=GAMMA):
    return np.stack(
        [lfilter([1], [1, -g], x[:, ::-1, j], axis=1)[:, ::-1] for j, g in enumerate(gamma)], -1
    ).astype("f")


def critic_input(a):
    # Last column is longitudinal distance error at the current decision.
    return np.concatenate([a[:, :, :88], a[:, :, 113:114]], -1).clip(-5, 5)
