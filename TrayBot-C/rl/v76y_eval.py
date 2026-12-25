"""固定球转向补测。分别报告原轨迹、相邻入坡指令和高杆运动档。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np
from e6 import check, write
from v761_eval import MODES, simulate, stick

HEIGHTS = (630, 730, 830, 930, 1030)
RATES = (0.6, 1.0, 1.5, 1.8, 1.9, 2.0)


def matrix(speed, yaw, height, mode, *, reverse=True):
    cmd = np.zeros((1900, 2))
    cmd[200:1450, 0] = speed
    cmd[600:900, 1] = yaw
    cmd[900:1200, 1] = -yaw if reverse else yaw
    spec = dict(kind="flat", speed=1.2, seed=0, sport=True, height=height, mode=mode)
    return spec, cmd


def adjacent(original, degrees):
    # Keep the original throttle. The integral of the yaw increment is in degrees.
    cmd = original[:2300].copy()
    z = np.sin(np.pi * (np.arange(100) + 0.5) / 100) ** 2
    cmd[925:1025, 1] += np.deg2rad(degrees) * z / (0.01 * z.sum())
    return dict(kind="flat", speed=1.2, seed=0, arena=True), cmd


def steer(job, *, pure=False):
    weights, half, v, w, height, mode, reverse = job
    k = 1 + half
    spec, cmd = matrix(v, w, height, mode, reverse=reverse)
    if pure:
        spec["pure"] = True
    m, x = simulate(weights, dict(spec, half=half, audit=True), cmd)
    speed, yaw = np.abs(x[:, 6:8] - x[:, 8:10]).mean(0)
    # Measure inner-wheel load in full 20 ms blocks, not at a contact solver sample.
    contact = x[6000 * k : 7600 * k, 29 + int(v * w < 0)]
    n = len(contact) // (20 * k)
    block = contact[: n * 20 * k].reshape(n, 20 * k).mean(1)
    arc = x[6000 * k : 13000 * k]
    result = dict(
        half=half, speed=v, yaw=w, height=height, mode=mode, reverse=reverse,
        end=m["end"], seconds=m["duration_s"], tilt=m["max_tilt_deg"],
        speed_mae=speed, yaw_mae=yaw, stop=m["stop_mae"],
        arc_yaw=np.abs(arc[:, 7] - arc[:, 9]).mean() if len(arc) else None,
        unloaded_ms=int((block < 5).sum()) * 20,
        passed=m["end"] == "time" and speed <= 0.10 and yaw <= 0.10 and m["stop_mae"] <= 0.05,
    )
    if pure:
        raw = cmd[np.arange(len(x)) // (10*k)]
        result.update(raw_v=np.abs(x[:, 6]-raw[:, 0]).mean(), raw_w=np.abs(x[:, 7]-raw[:, 1]).mean())
    return result


def entrance(job):
    weights, half, deg, log = job
    spec, cmd = adjacent(log, deg)
    m, x = simulate(weights, dict(spec, half=half), cmd)
    arrival = np.flatnonzero(x[:, 11] > 11)
    return dict(
        half=half, delta_deg=deg, end=m["end"], seconds=m["duration_s"],
        tilt=m["max_tilt_deg"], x_at_y11=x[arrival[0], 10] if len(arrival) else None,
        v15_16=x[15000:16000, 6].mean() if len(x) >= 16000 else None,
    )


def intermediate(weights, out):
    """非预设高度的补测，单独保存，不并入十构型的分母。"""
    with ThreadPoolExecutor(18) as pool:
        rows = list(pool.map(steer, product(
            [weights], [False, True], [-1.9, -1.8, -1.7, 1.7, 1.8, 1.9],
            [1.70, 1.85, 1.95, 2.0], [680, 780, 880, 980], MODES, [True]
        )))
    write(out / "intermediate.tsv", rows)
    print("intermediate", sum(r["end"] == "time" for r in rows), sum(r["passed"] for r in rows), len(rows))


def run(weights, out, full=False):
    out.mkdir(exist_ok=False)
    log = stick()
    with ThreadPoolExecutor(18) as pool:
        rows = list(pool.map(steer, product(
            [weights], [False, True], [-1.9, 1.9], [sign * w for w in RATES for sign in (-1, 1)],
            HEIGHTS, MODES, [True, False] if full else [True]
        )))
        nearby = list(pool.map(entrance, product(
            [weights], [False, True], np.arange(-1.5, 1.6, 0.25), [log]
        )))
    write(out / "matrix.tsv", rows)
    write(out / "entrance.tsv", nearby)
    summary = []
    for h, reverse, w in product([False, True], [True, False] if full else [True], RATES):
        group = [r for r in rows if (r["half"], r["reverse"], abs(r["yaw"])) == (h, reverse, w)]
        ok = [r for r in group if r["end"] == "time"]
        check(len(group) == 40, "steering matrix")
        summary.append(dict(
            half=h, reverse=reverse, yaw=w, completed=len(ok),
            forward=sum(r["speed"] > 0 for r in ok), backward=sum(r["speed"] < 0 for r in ok),
            passed=sum(r["passed"] for r in group),
            v=np.mean([r["speed_mae"] for r in ok]) if ok else None,
            w=np.mean([r["yaw_mae"] for r in ok]) if ok else None,
            unload=np.mean([r["unloaded_ms"] for r in group]),
        ))
    write(out / "summary.tsv", summary)
    print("turns", [r["completed"] for r in summary])
    print("arena", [sum(r["end"] == "time" and r["half"] == h for r in nearby) for h in (False, True)])
    if full:
        intermediate(weights, out)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("weights", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--full", action="store_true", help="额外复测持续同向转弯")
    args = cli.parse_args()
    run(np.load(args.weights), args.out, args.full)
