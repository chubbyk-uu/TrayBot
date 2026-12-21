"""用控制器之外的 MuJoCo 接触记录核对逐轮估计。覆盖长台阶两端的上、下沿。"""
import argparse
import csv
import itertools
import json
import os
import random
import shlex
import subprocess
import tempfile
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from run_paths import new_run_target

import numpy as np

from generalization import command
from reproduce import ROOT
from roads import summarize

# Each event is matched once. Keep even a single physics tick in the raw score.
TOLERANCE_US = 6000
SUSTAINED_US = 8000
NAMES = ["t_us", "imu_us", "support_valid"] + [
    f"{a}{s}{b}" for s in "LR" for a, b in [
        ("normal_", ""), ("wheel_touch_", ""), ("wheel_", "_x"),
        ("est_air_", ""), ("est_load_", "_N"), ("road_torque_", "_Nm"),
    ]
]


def jobs():
    # Wide plateau / trough to separate the approach from the departure.
    test = itertools.product(("step", "groove"), ("both", "left", "right"),
                             (.8, 1.45, 2.15), (6, 14, 24), (False, True), (1, .5))
    for i, (kind, side, speed, height, sharp, dt) in enumerate(test):
        cmd = command(kind, speed, 58000 + i // 2, side, height, 1.5, dt,
                      height=(680, 830, 980)[(i // 4 + i // 12) % 3],
                      mode=("fixed_mass", "linear_density")[i // 4 % 2], sharp=sharp)
        yield f"{kind}-{side}-{speed}-{height}-{'box' if sharp else 'grid'}-{dt}", cmd


def varied_jobs():
    # Extra validation of the estimator only. Long surfaces keep the two
    # edge windows disjoint, even for the shortest plateau in this set.
    rng = random.Random(897473)
    for i, (block, kind, side) in enumerate(itertools.product(
            range(16), ("step", "groove"), ("left", "right", "both"))):
        speed = round(rng.uniform(.64, 2.92), 4)
        cmd = command(kind, speed, 63000 + i, side, round(rng.uniform(4., 26.), 4),
                      round(rng.uniform(.8, 1.8), 4), .5 if block % 2 else 1,
                      start=round(speed * rng.uniform(1.64, 2.12), 4),
                      height=rng.randrange(660, 1011), mode=("fixed_mass", "linear_density")[block // 4 % 2],
                      sharp=bool(block // 2 % 2))
        yield f"{kind}-{side}-{block:02}", cmd


def changes(state):
    return np.flatnonzero(state[1:] != state[:-1]) + 1


def pairs(actual, estimated, times):
    # Resolve close brief bounces by shortest absolute delay, irrespective of sign.
    options = []
    for i in actual:
        lo, hi = np.searchsorted(times[estimated], [times[i] - TOLERANCE_US, times[i] + TOLERANCE_US + 1])
        options.extend((abs(times[j] - times[i]), i, j) for j in estimated[lo:hi])
    assignment = {}
    used = set()
    for _, i, j in sorted(options):
        if i not in assignment and j not in used:
            assignment[i] = j
            used.add(j)
    return assignment, set(estimated) - used


def analyze(path, m, case):
    with path.open() as f:
        header = f.readline().strip().split(",")
        data = np.loadtxt(f, delimiter=",", usecols=[header.index(k) for k in NAMES], ndmin=2)
    table = dict(zip(NAMES, data.T))
    if len(data) != m["log_frames"] or not np.all(table["support_valid"]):
        raise ValueError(f"{case} 估计缺失")
    times = table["t_us"].astype(int)
    dt = int(times[1] - times[0])
    if not np.all(np.diff(times) == dt):
        raise ValueError(f"{case} 时间不连续")
    sample = times == table["imu_us"]
    road = m["road"]
    counts, events = Counter(), []
    for s in "LR":
        normal = table["normal_" + s]
        touching = table["wheel_touch_" + s].astype(bool)
        predicted = table["est_air_" + s].astype(bool)
        active = road["side"] == "both" or road["side"][0].upper() == s
        primary = s if active else road["side"][0].upper()
        axle = table[f"wheel_{primary}_x"]
        entry, exit_ = road["start_m"], road["end_m"]
        up, down = (entry, exit_) if road["kind"] == "step" else (exit_, entry)

        def edge(i):
            if abs(axle[i] - up) <= .20:
                return "up"
            if abs(axle[i] - down) <= .20:
                return "down"
            return "other"

        for name, truth in (("unloaded", normal < 1), ("separated", ~touching)):
            for cut, valid in (("physics", np.ones_like(sample)), ("sensor", sample)):
                for what, cond in (("tp", truth & predicted), ("fp", ~truth & predicted),
                                   ("fn", truth & ~predicted), ("tn", ~truth & ~predicted)):
                    counts[f"{name}_{cut}_{what}"] += int(np.count_nonzero(valid & cond))
            actual, estimated = changes(truth), changes(predicted)
            for air, verb in ((True, "lift"), (False, "land")):
                match, unused = pairs(actual[truth[actual] == air], estimated[predicted[estimated] == air],
                                      times)
                for i, j in [*match.items(), *((k, None) for k in actual if truth[k] == air and k not in match),
                             *((None, k) for k in sorted(unused))]:
                    pos = j if i is None else i
                    duration = None
                    start = pos
                    if i is not None:
                        n = np.searchsorted(actual, i)
                        if air:
                            end = actual[n + 1] if n + 1 < len(actual) else len(times)
                        else:
                            start = actual[n - 1] if n else 0
                            end = i
                        duration = int((end - start) * dt)
                    events.append(dict(case=case, wheel=s, primary=active, definition=name,
                                       edge=edge(start), event=verb, flight_us=duration,
                                       truth_us=int(times[i]) if i is not None else None,
                                       estimate_us=int(times[j]) if j is not None else None,
                                       error_us=int(times[j] - times[i]) if i is not None and j is not None else None))
        light = sample & (normal >= 1.) & (normal < 20.)
        counts["light"] += int(np.count_nonzero(light))
        counts["light_false"] += int(np.count_nonzero(light & predicted))
        counts["low_but_touching"] += int(np.count_nonzero(sample & touching & (normal < 1.)))
        counts["loaded_samples"] += int(np.count_nonzero(sample & (normal >= 20.)))
        counts["loaded_false"] += int(np.count_nonzero(sample & (normal >= 20.) & predicted))
    return counts, events


def trial(args, job):
    case, cmd = job
    with tempfile.TemporaryDirectory(dir=args.tmp) as work:
        target = Path(work) / "episode"
        command = [*cmd, "--hardware", args.hardware]
        result = subprocess.run([args.exe, *command, "--out", target], cwd=ROOT)
        m = json.loads((target / "metrics.json").read_text())
        if result.returncode != int(not m["pass"]):
            raise ValueError(f"{case} 仿真退出码异常")
        if m["trial"].get("hardware", "base") != args.hardware:
            raise ValueError("底盘与试验配置不一致")
        summarize(("contact", case, "mpc21", command), m, wheel_limit=args.wheel_limit)
        counts, events = analyze(target / "telemetry.csv", m, case)
        row = {"case": case, "pass": m["pass"], "end": m["end"],
               "covered": m["road"]["covered"], "cmd": shlex.join(command),
               "replay_sha256": m["replay_sha256"], **counts}
        return row, events, counts


def score(counts, events):
    result = dict(counts)
    for label in ("separated", "unloaded"):
        for cut in ("sensor", "physics"):
            key = label + "_" + cut
            tp, fp, fn = (counts[f"{key}_{s}"] for s in ("tp", "fp", "fn"))
            result[key] = {"precision": tp / (tp + fp) if tp + fp else None,
                           "recall": tp / (tp + fn) if tp + fn else None}
        for way, verb in itertools.product(("up", "down", "all"), ("lift", "land")):
            rows = [r for r in events if (way == "all" or r["edge"] == way)
                    and r["definition"] == label and r["event"] == verb]
            actual = [r for r in rows if r["truth_us"] is not None]
            sustained = [r for r in actual if r["flight_us"] >= SUSTAINED_US]
            delta = [r["error_us"] for r in actual if r["error_us"] is not None]
            result[f"{label}_{way}_{verb}"] = {
                "actual": len(actual), "matched": len(delta), "false": len(rows) - len(actual),
                "sustained": len(sustained),
                "sustained_matched": sum(r["error_us"] is not None for r in sustained),
                "median_us": float(np.median(delta)) if delta else None,
                "p95_abs_us": float(np.percentile(np.abs(delta), 95)) if delta else None,
            }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    parser.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1))
    parser.add_argument("--tmp", type=Path)
    parser.add_argument("--varied", action="store_true", help="另测 96 局连续随机参数的台阶与凹槽")
    catalog = json.loads((ROOT / "hardware.json").read_bytes())
    parser.add_argument("--hardware", choices=["base", *catalog], default="d250")
    args = parser.parse_args()
    args.wheel_limit = 4 if args.hardware == "base" else catalog[args.hardware]["wheel_motor"]["continuous"]
    args.exe = args.exe.resolve()
    if not args.exe.is_file() or args.jobs < 1 or not new_run_target(args.out):
        parser.error("请检查程序、并发数与 run 下的新输出目录")
    args.out.mkdir(parents=True)
    cases, events, counts = [], [], Counter()
    manifest = varied_jobs() if args.varied else jobs()
    with ThreadPoolExecutor(args.jobs) as pool:
        for row, edges, totals in pool.map(lambda j: trial(args, j), manifest):
            cases.append(row)
            events.extend(edges)
            counts.update(totals)
    for name, rows in (("cases", cases), ("events", events)):
        with (args.out / (name + ".csv")).open("x", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    report = score(counts, events)
    report["tolerance_us"] = TOLERANCE_US
    report["sustained_us"] = SUSTAINED_US
    report["cases"] = len(cases)
    report["covered"] = sum(r["covered"] for r in cases)
    report["passed"] = sum(r["pass"] for r in cases)
    (args.out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(report["cases"], report["covered"], report["unloaded_sensor"], report["separated_sensor"])


if __name__ == "__main__":
    main()
