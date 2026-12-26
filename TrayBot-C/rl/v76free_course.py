"""2b 与联合对照沿用纯 PPO 道路生成器及七类配额。只在平地脚本中分层抽样高速动作。"""
import random

from v76pure_course import plan

BATCHES = {"2b": 1700, "3": 2450}


def course(stage, bank, stream=0):
    if stage not in BATCHES or not 0 <= bank < BATCHES[stage] // 50:
        raise ValueError("free road stage or bank")
    # The flat skills already exist. Increase terrain difficulty in the first 500 batches.
    level = min(1., .4 + .06 * bank) if stage == "2b" else 1.
    specs = plan(stage, bank, level, stream)
    for s in specs:
        if s["group"] != "script":
            continue
        # Each cycle has six slots per maneuver, shuffled among five banks.
        cycle = bank // 5
        slot = (s["seed"] % 1_000_000 - 240 * cycle - 36) // 4
        assert 0 <= slot < 6
        if slot >= 3:
            continue
        k = cycle * 3 + slot
        design = (k + {"turn": 0, "straight": 2, "brake": 5, "slalom": 7}[s["task"]]) % 10
        rng = random.Random(s["seed"] + 30_000_000)
        s.update(height=630 + 100 * (design // 2), mode=("fixed_mass", "linear_density")[design % 2],
                 speed=rng.uniform(2.95, 3.15))
        if s["task"] in ("turn", "slalom"):
            s["yaw"] = (-1 if (k + k // 10) % 2 else 1) * rng.uniform(.48, .60)
    return level, specs
