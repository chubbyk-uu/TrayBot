"""从 V1 闭环记录识别短时响应，供 MPC 线性化复核。"""

import json
import sys
from pathlib import Path

import numpy as np
from traces import open_trace


def identify(root):
    f = root / "telemetry.csv"
    wanted = [
        "t_us",
        "demand_yaw",
        "estimate_yaw",
        "yaw",
        "demand_v",
        "estimate_v",
        "desired_pitch",
        "estimate_pitch",
        "q_pitch",
        "q_roll",
        "tau_P",
        "tau_T",
    ]
    with open_trace(f) as stream:
        columns = stream.readline().decode().strip().split(",")
        data = np.loadtxt(stream, delimiter=",", usecols=[columns.index(k) for k in wanted])
    t, w, y, truth, _v, _s, lean, body, *_ = data[(data[:, 0] % 10000) == 0].T
    valid = (t[:-1] > 5900000) & (t[:-1] < 10800000)
    u = np.array([w[:-1] - y[:-1], np.diff(w, prepend=0)[:-1]]).T
    dy = np.diff(y)
    coeff = np.linalg.lstsq(u[valid], dy[valid], rcond=None)[0]
    rms = lambda x: float(np.mean(x * x) ** 0.5)
    return {
        "trajectory": str(root),
        "yaw_tracking": float(coeff[0]),
        "yaw_delta": float(coeff[1]),
        "yaw_hold_rms": rms(dy[valid]),
        "yaw_one_step_rms": rms((dy - u @ coeff)[valid]),
        "pitch_tracking_rms_rad": rms(lean - body),
        "yaw_gyro_rms": rms(y - truth),
    }


if __name__ == "__main__":
    print(json.dumps([identify(Path(d)) for d in sys.argv[1:]], indent=2))
