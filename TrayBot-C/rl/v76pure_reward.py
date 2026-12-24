"""同一套速度参考贯穿采样和奖励。球真值与轮地真值只参与训练侧评估。"""

import numpy as np
from v76pure_sample import metrics


def terms(m, free=False):
    def exp(x, width):
        return np.exp(-np.abs(x) / width)

    def kernel(x, width):
        return 1.0 / (1.0 + (x / width) ** 2)

    # These errors are means over the actual 1 ms reference schedule,
    # not errors reconstructed from the last command in a 20 ms interval.
    e = m["ev"]
    pitch = m["pitch"]
    future = pitch + 0.12 * m["tilt_rate"]
    growing = np.maximum(abs(future) - np.maximum(0.36, abs(pitch)), 0.0)
    stopped = (
        (m["raw_v"] == 0)
        & (m["raw_w"] == 0)
        & (m["mid_raw_v"] == 0)
        & (m["mid_raw_w"] == 0)
        & (abs(m["mid_ref_v"]) < 0.001)
        & (abs(m["mid_ref_w"]) < 0.001)
    )
    locked = stopped & (m["parked"] > 0.5)
    # No incentive to remain unlocked. Position is measured in the actual
    # latched frame, including any sliding invisible to the wheel encoders.
    distance = np.hypot(m["park_dx"], m["park_dy"])
    parts = {
        "alive": np.full_like(e, 0.20),
        "speed": 0.43 * exp(e, 0.12) + 0.27 * exp(e, 0.55) + 0.27 * exp(e, 1.8),
        "yaw": 0.48 * kernel(m["ew"], 0.18),
        "path": 0.18 * kernel(m["cross"], 0.12),
        "attitude": 0.18 * kernel(m["lean"], 0.38) + 0.12 * kernel(growing, 0.10),
        "smooth": 0.04 * kernel(m["sat"], 0.25) + 0.06 * kernel(m["slew"], 0.20),
        "park": locked * (0.22 * kernel(distance, 0.01) + 0.15 * exp(distance, 0.08)),
    }
    if free:
        r = m["ball_rms"]
        excess = np.maximum(m["ball_peak"] - 0.035, 0.0)
        # A push can move a latched chassis. Keep its position incentive and
        # relax only the extra quiet-tray cost until it settles again.
        settled = 1.0 / (1.0 + (m["v"] / 0.08) ** 2 + (m["rate"] / 0.25) ** 2)
        motion = 0.08 * (1.0 - kernel(m["joint_rate"], 0.035)) + 0.05 * (
            1.0 - kernel(m["tray_slew"], 0.004)
        )
        parts.update(
            ball=0.16 * kernel(r, 0.012)
            + 0.48 * kernel(r, 0.060)
            + 0.25 * exp(m["ball_peak"], 0.12),
            outward=-0.08 * (1.0 - kernel(m["outward"], 0.20)),
            excess=-0.06 * (1.0 - kernel(excess, 0.065)),
            tray=0.05 * kernel(m["tray_slew"], 0.04)
            + locked * (0.13 - settled * motion),
        )
    return parts


def score(rows, free=False):
    m = metrics(rows)
    reward = sum(terms(m, free).values()) * (m["dt"] / 0.02) - 11.0 * (m["end"] > 1)
    return reward.astype(np.float32)
