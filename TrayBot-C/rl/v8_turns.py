"""在驾驶场坡道上测试合成的标准档转向指令。每条只统计第一次终止。"""

import argparse
import random
from pathlib import Path

import numpy as np
from v8_archive import save
from v8_stop import parent
from v76pure_sample import Sampler, metrics, native

DEV = 2_027_000_000
TRAIN = 2_026_000_000


def approach(seed, grade, side, height=830, mode="fixed_mass"):
    rng = random.Random(seed)
    order = [j for j in range(1, 6) if j != grade]
    rng.shuffle(order)
    speed = rng.uniform(0.94, 1.20)
    turn = side * rng.uniform(0.34, 0.60)
    # Vary onset, duration and speed independently of the recorded gamepad run.
    t = 10 * rng.randint(270, 475)
    duration = 10 * rng.randint(60, 130)
    knots = [
        [0, 0, 0],
        [400, speed, 0],
        [t, speed * rng.uniform(0.63, 1), turn],
        [t + duration, speed, -turn],
        [t + 2 * duration, speed, 0],
        [11000, 0, 0],
    ]
    return {
        "kind": "arena",
        "group": "arena",
        "task": "turn",
        "spawn": 1,
        "station_order": [grade, *order],
        "seed": seed,
        "height": height,
        "mode": mode,
        "fixed": False,
        "deck": "learned",
        "speed": 0.0,
        "tilt": 0.0,
        "challenge": {},
        "seconds": 16,
        "source": "command",
        "knots": knots,
    }


def validation(half):
    return [dict(approach(DEV + i, 2 + i // 8, (-1) ** i), half=half) for i in range(24)]


def measure(s, lane):
    m = metrics(lane)
    j = int(np.flatnonzero(m["end"])[0])
    end = native.reasons[int(m["end"][j])]
    if end == "numeric":
        raise FloatingPointError(s)
    live = slice(j + 1)
    return {
        "seed": s["seed"],
        "half": s["half"],
        "grade": 4 * s["station_order"][0],
        "turn": s["knots"][2][2],
        "end": end,
        "seconds": round(float(m["dt"][live].sum(dtype=np.float64)), 4),
        "peak_mm": 1000 * float(m["ball_peak"][live].max()),
        "rms_mm": 1000
        * float(np.sqrt(np.average(m["ball_rms"][live] ** 2, weights=m["dt"][live]))),
        "furthest_x": float(m["x"][live].max()),
        "speed_mae": float(np.average(m["ev"][live], weights=m["dt"][live])),
        "yaw_mae": float(np.average(m["ew"][live], weights=m["dt"][live])),
    }


def check(tray, half, drive=None):
    specs = validation(half)
    env = Sampler(specs)
    rows = env.collect(parent(8050) if drive is None else drive, tray, count=800)
    return [measure(s, r) for s, r in zip(specs, rows, strict=True)]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("weights", type=Path, nargs="+")
    parser.add_argument("--controls", action="store_true")
    args = parser.parse_args()
    results = []
    if args.controls:
        from v8_baseline import tray_weights
        from v76tray import frozen_chassis

        for arm, drive in (("v76-ppo", frozen_chassis()), ("8050-ppo", parent(8050))):
            for half in [False, True]:
                results.extend(dict(arm=arm, **s) for s in check(tray_weights()[2], half, drive))
    for path in args.weights:
        for half in [False, True]:
            scores = check(np.load(path), half)
            results.extend(dict(arm=path.stem, **s) for s in scores)
            print(
                path.stem,
                half,
                sum(s["end"] == "time" for s in scores),
                sum(s["end"] == "time" and s["peak_mm"] <= 100 for s in scores),
                round(np.mean([s["peak_mm"] for s in scores]), 2),
                sum(s["furthest_x"] >= -23.5 for s in scores),
                flush=True,
            )
    save(args.out, results)
