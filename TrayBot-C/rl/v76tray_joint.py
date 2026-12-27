"""单阶段训练自由球托盘。底盘和执行器固定，分层配额仅用于训练。"""
import math
import random
from concurrent.futures import ThreadPoolExecutor

from v76pure_course import example

TOTAL = 4900
RAMP = 24
SCALE, FLOOR = .5, .006
BASE = 1_700_000_000
GROUPS = ("park", "script", "manual", "edge", "terrain", "disturbance")
# The last group reserves one lane per bank for the driving arena.
SLOTS = [(10, 12, 7, 7, 7, 5)] * 3 + [(9, 12, 8, 7, 7, 5), (9, 12, 7, 8, 8, 4)]
QUOTA = dict(zip(GROUPS, map(sum, zip(*SLOTS))))


def cap(batch):
    return .04 * math.pow(.015 / .04, (batch - 1) / (TOTAL - 1))


def plan(bank, stream=0, *, base=BASE):
    if not (0 <= bank < TOTAL // 50 and 0 <= stream <= 9):
        raise ValueError("invalid bank or stream")
    cycle, offset = divmod(bank, 5)
    seed = base + stream * 100_000 + 48 * bank
    level = min(1., bank / RAMP)
    rng = random.Random(seed)
    rows = []
    for col, group in enumerate(GROUPS):
        first = cycle * QUOTA[group] + sum(row[col] for row in SLOTS[:offset])
        designs = list(range(10))
        rng.shuffle(designs)
        for j in range(SLOTS[offset][col]):
            k = first + j
            source, variant = group, k
            design = designs[j % 10]
            if group == "park":
                # Four full holds, one 64 s hold, then pushes and restart.
                variant = 0 if j < 5 else 1 + (j - 5 + bank) % 5
            elif group == "script":
                # One positive high-speed lane per maneuver, rotating through all ten designs.
                if j < 4:
                    design = (bank + 3 * j) % 10
            elif group in ("edge", "terrain"):
                # Rotate through the original generator's straight and turning variants.
                turn = rng.randrange(3) == 0
                source = "combined" if turn else "single"
                if group == "edge":
                    variants = (2, 3, 4)
                else:
                    variants = (0, 1, 5, 6, 7) if turn else (0, 1, 5, 6, 7, 10, 11)
                variant = (k // len(variants)) * (8 if turn else 12) + variants[k % len(variants)]
            elif group == "disturbance":
                if j == 0:
                    source, variant = "arena", bank
                else:
                    variant = 6 * bank + j - 1 if j <= 2 else 6 * bank + (3 if j == 3 else 4)
            s = example("2a", source, variant, design, seed + len(rows), level)
            if group == "park" and j == 4:
                s["seconds"] = 64
            if group == "script" and j < 4:
                s["speed"] = rng.uniform(2.95, 3.15) * (.12 + .88 * level)
                if j in (0, 1):
                    sign = -1 if (bank + bank//10 + j) % 2 else 1
                    s["yaw"] = sign * rng.uniform(.48, .60) * (.25 + .75*level)
            if group in ("edge", "terrain"):
                s["group"] = group
            rows.append(s)
    for i, s in enumerate(rows):
        if s["task"] == "unforced":
            pushed = rows[i + 1]
            rows[i] = dict(pushed, seed=s["seed"], task="unforced", push=[0., 0.], pair=pushed["seed"])
    rng.shuffle(rows)
    return rows


def monitor(drive, tray, batch):
    """关闭探索，按原生口径检查长驻车和全速制动。诊断不参与模型选择。"""
    from v76tray_eval import cases, evaluate
    probes = [c for c in cases() if c[0].startswith("park/") or
              (c[0].startswith(("M3/", "brake/")) and c[1]["speed"] == 3)]
    assert len(probes) == 29
    with ThreadPoolExecutor(16) as pool:
        rows = list(pool.map(evaluate, [(None, "ema", drive, tray, False, c) for c in probes]))
    return [dict(batch=batch, **s) for s in rows]
