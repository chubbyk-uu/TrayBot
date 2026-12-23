"""按真实时间积分的 V6.1 奖励，路测和连续驾驶共享同一量纲。"""

import numpy as np
from e6 import check
from v5_reward import GAMMA


def rewards(b):
    a = b.data
    dt, err, late, yaw, ball, edge, vel, lean, path, work, change, stop, peak = a[:, :, 100:113].transpose(
        2, 0, 1
    )
    check(np.array_equal(dt > 0, b.valid) and b.hz in (50, 100), "决策时长")
    v = a[:, :, 114]
    idle = (abs(v) < 1e-5) & (abs(a[:, :, 35]) < 1e-5)
    drift = idle * (np.cumsum(~idle, 1) == 0) * a[:, :, 113]
    # In manual mode the reference in the integrated costs is independently
    # shaped from the raw stick. Scripted cases already supply a smooth profile.
    rate = (
        6 * err
        + 24 * late
        + 5 * yaw
        + ball / 0.012**2
        + 3 * edge / 0.05**2
        + 0.4 * vel / 0.5**2
        + 0.25 * lean / 0.25**2
        + 5 * path
        + 0.001 * work
        + 3 * change
        + 48 * stop
        + 36 * idle * err
    ) / np.maximum(dt, 1e-7) + 12 * drift
    new_peak = np.diff(np.maximum.accumulate(peak, 1), axis=1, prepend=np.float32(0))
    task = -0.05 * dt * np.minimum(rate, 48) - 5 * new_peak
    risk = np.zeros_like(task)
    for i, r in enumerate(b.rows):
        t = r["decisions"] - 1
        check(t >= 0 and abs(dt[i].sum(dtype=float) - r["duration_s"]) < 0.0001, "时钟")
        if r["end"] != "time":
            risk[i, t] = -50.0
        elif "road" in r and not (r["road"]["covered"] and r["road"]["on_target"]):
            task[i, t] -= 3.0
    return np.stack([task, risk], -1)


def gamma(hz):
    return np.asarray(GAMMA) ** (100 / hz)


def advantage(task, risk):
    return (task - task.mean()) / max(task.std(), 1e-6) + risk / 10


if __name__ == "__main__":
    from v5 import Batch

    for hz in (50, 100):
        data = np.zeros((1, hz * 16, 171), "f")
        data[:, :, 100] = 1.0 / hz
        data[:, hz * 2 : hz * 12, 114] = 1.0
        row = dict(decisions=16 * hz, end="time", duration_s=16)
        b = Batch([row], data, None, hz)
        values = []
        for col, val, t in [
            (101, 0.15, 5),
            (108, 0.18, 6),
            (104, 0.02**2, 7),
            (111, 0.04, 15),
            (110, 0.002, 0),
            (113, 0.03, 0),
        ]:
            data[:, hz * t : hz * (t + 1), col] = val / hz if col != 113 else val
            values.append(float(rewards(b).sum()))
            data[:, :, col] = 0
        check(max(values) < 0 and rewards(b).sum() == 0, "代价方向")
        row["end"] = "rim"
        check(rewards(b).sum() == -50, "失败")
        if hz == 50:
            prior = values
        else:
            check(np.allclose(values, prior), "积分")
        check(np.allclose(gamma(hz) ** hz, np.asarray(GAMMA) ** 100), "折扣")
        print(hz, values)
    check(np.allclose(advantage(np.zeros(3), np.array([0.0, 1e-7, -50.0])), [0.0, 1e-8, -5.0]), "风险")
