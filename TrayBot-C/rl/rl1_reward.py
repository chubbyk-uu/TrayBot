"""RL-1 驾驶场奖励：补齐横滚趋势、轮端/云台持续截限与全速域盘面球速分辨力。"""

import numpy as np
from v76pure_sample import metrics


def terms(m, free=False):
    def exp(x, width):
        return np.exp(-np.abs(x) / width)

    def kernel(x, width):
        return 1.0 / (1.0 + (x / width) ** 2)

    e = m["ev"]
    ew = m["ew"]
    pitch = m["pitch"]
    future_p = pitch + 0.12 * m["tilt_rate"]
    growing_p = np.maximum(np.abs(future_p) - np.maximum(0.36, np.abs(pitch)), 0.0)

    # Roll outward trend: normal 4–10 deg cross-slope or inward recovery pays zero penalty.
    roll = m["roll"]
    future_r = roll + 0.10 * m["roll_rate"]
    growing_r = np.maximum(np.abs(future_r) - np.maximum(0.24, np.abs(roll)), 0.0)

    stopped = (
        (m["raw_v"] == 0)
        & (m["raw_w"] == 0)
        & (m["mid_raw_v"] == 0)
        & (m["mid_raw_w"] == 0)
        & (np.abs(m["mid_ref_v"]) < 0.001)
        & (np.abs(m["mid_ref_w"]) < 0.001)
    )
    locked = stopped & (m["parked"] > 0.5)
    distance = np.hypot(m["park_dx"], m["park_dy"])

    sat = m["sat"]
    parts = {
        "alive": np.full_like(e, 0.20),
        "speed": 0.43 * exp(e, 0.12) + 0.27 * exp(e, 0.55) + 0.27 * exp(e, 1.8),
        # Keep tight yaw precision while preserving gradient in 0.15–0.60 rad/s roll-swing errors.
        "yaw": 0.36 * kernel(ew, 0.16) + 0.18 * exp(ew, 0.55),
        "path": 0.18 * kernel(m["cross"], 0.12),
        "attitude": 0.16 * kernel(m["lean"], 0.38)
        + 0.08 * kernel(growing_p, 0.10)
        + 0.08 * kernel(growing_r, 0.10),
        # Mild cost for brief spikes, clear penalty for sustained wheel saturation.
        "smooth": 0.08 * kernel(sat, 0.18) + 0.06 * kernel(m["slew"], 0.20) - 0.04 * (sat ** 2),
        "park": locked * (0.22 * kernel(distance, 0.01) + 0.15 * exp(distance, 0.08)),
    }
    if free:
        r = m["ball_rms"]
        excess = np.maximum(m["ball_peak"] - 0.035, 0.0)
        settled = 1.0 / (1.0 + (m["v"] / 0.08) ** 2 + (m["rate"] / 0.25) ** 2)
        motion = 0.08 * (1.0 - kernel(m["joint_rate"], 0.035)) + 0.05 * (
            1.0 - kernel(m["tray_slew"], 0.004)
        )
        # Preserve gradient across 0.5–0.9 m/s high-speed center crossings and outward rolls:
        # lateral by_danger_speed does not penalize recentering from |by| >= 40 mm, while
        # omnidirectional ball_speed mildly dampens any >0.50 m/s peak speed.
        outward = m["outward"]
        bspd_hi = np.maximum(m["ball_speed_peak"] - 0.50, 0.0)
        by_excess = np.maximum(m["by_peak"] - 0.025, 0.0)
        by_out = m["by_outward"]
        by_cross = np.maximum(m["by_danger_speed"] - 0.25, 0.0)
        # Allow brief <=5 ms (25% duty) gimbal rescue torques; penalize sustained clipping.
        sustained_tray_sat = np.maximum(m["tray_sat"] - 0.25, 0.0) / 0.75
        roll_sat = m["roll_sat"]
        parts.update(
            ball=0.16 * kernel(r, 0.012)
            + 0.48 * kernel(r, 0.060)
            + 0.25 * exp(m["ball_peak"], 0.12),
            outward=-0.06 * (1.0 - kernel(outward, 0.22)) - 0.06 * (1.0 - exp(outward, 0.65)),
            ball_speed=-0.04 * (1.0 - exp(bspd_hi, 0.45)),
            lat_roll=-0.05 * (1.0 - kernel(by_excess, 0.055))
            - 0.08 * (1.0 - exp(by_out, 0.50))
            - 0.06 * (1.0 - exp(by_cross, 0.45)),
            excess=-0.06 * (1.0 - kernel(excess, 0.065)),
            gimbal_sat=-0.08 * (sustained_tray_sat ** 2) - 0.04 * (roll_sat ** 2),
            tray=0.05 * kernel(m["tray_slew"], 0.04) + locked * (0.13 - settled * motion),
        )
    return parts


def score(rows, free=False):
    m = metrics(rows)
    reward = sum(terms(m, free).values()) * (m["dt"] / 0.02) - 11.0 * (m["end"] > 1)
    return reward.astype(np.float32)
