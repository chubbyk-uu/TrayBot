"""RL-1 16 组混合课程：12 组驾驶场与 4 组基础课均匀交替，固定球叠加多轴摆盘反作用。"""

import random

from drive_motion import training_bank
from v8_course import plan as foundation_plan

FOUNDATION_SEED = 2_140_000_000
LANES = 48
HORIZON = 128
BANK = 50


def attach_swing(specs, bank, level):
    """Fixed-ball only: add multi-axis world-frame tray swings to half of dynamic arena lanes."""
    out = []
    for i, s in enumerate(specs):
        s = dict(s)
        if s.get("fixed") and s.get("group") != "park" and s.get("task") not in ("hold", "restart"):
            # Rotate 6 modes: 3 level (keep clean nominal), 3 swung (roll, pitch, dual indep).
            slot = (i + bank) % 6
            if slot >= 3 and level > 0.05:
                rng = random.Random(s["seed"] + 77_777)
                amp_p = level * rng.uniform(0.17, 0.23)
                amp_r = level * rng.uniform(0.17, 0.23)
                fp = rng.uniform(2.3, 3.3)
                fr = rng.uniform(2.5, 3.6)
                phase = rng.uniform(0.0, 6.283185)
                if slot == 3:
                    # Pure roll swing (directly trains roll-disturbance yaw rejection).
                    s["swing"] = [0.0, amp_r, 0.0, fr, phase]
                elif slot == 4:
                    # Pure pitch swing.
                    s["swing"] = [amp_p, 0.0, fp, 0.0, 0.0]
                else:
                    # Dual-axis independent swing.
                    s["swing"] = [amp_p, amp_r, fp, fr, phase]
        out.append(s)
    return out


def mixed_bank(bank, *, fixed, level=1.0, seed_base=FOUNDATION_SEED):
    """16-bank cycle: slots 3, 7, 11, 15 are foundation (flat/park/3mps/roads), others are 12 arena banks."""
    if not 0 <= bank < 20000:
        raise ValueError("bank out of range")
    cycle, pos = divmod(bank, 16)
    if pos in (3, 7, 11, 15):
        f_idx = cycle * 4 + pos // 4
        # v8_course.plan ramps level = min(1.0, bank / 30). Offset >= 30 ensures full difficulty
        # (3 m/s scripts, 12-20 deg slopes, full obstacles) whenever level == 1.0.
        base_bank = int(round(30 * level))
        f_bank = min(194, base_bank + (f_idx % max(1, 195 - base_bank)))
        specs = foundation_plan(f_bank, seed_base=seed_base + (f_idx // max(1, 195 - base_bank)) * 20_000)
        if fixed and level >= 0.99:
            # Boost 3 m/s flat & turn coverage (incl. follow tray) so 12 arena banks
            # (<=1.9 m/s) do not dilute high-speed precision during fine-tuning.
            boost = 0
            for i, s in enumerate(specs):
                if s["group"] == "script" and s["speed"] < 2.6 and boost < 5:
                    rng_b = random.Random(s["seed"] + 55_555)
                    s = dict(s, speed=rng_b.uniform(2.8, 3.15))
                    if boost % 2 == 1:
                        s.update(deck="follow", follow=1.0, maneuver="turn",
                                 yaw=rng_b.choice([-1.0, 1.0]) * rng_b.uniform(0.45, 0.65))
                    specs[i] = s
                    boost += 1
        if not fixed:
            out = []
            for s in specs:
                s = dict(s, fixed=False, deck="learned")
                s.pop("wave", None)
                s.pop("follow", None)
                s.pop("swing", None)
                s.pop("friction", None)
                out.append(s)
            specs = out
        else:
            specs = attach_swing(specs, bank, level)
        return specs

    # Map remaining 12 slots -> arena bank index 0..11 within this cycle.
    arena_pos = pos - (pos // 4)
    arena_idx = cycle * 12 + arena_pos
    specs = training_bank(arena_idx, fixed=fixed, level=level)
    if fixed:
        specs = attach_swing(specs, bank, level)
    return specs
