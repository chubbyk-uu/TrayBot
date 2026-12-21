"""逐一比较模型改动。复用 D250 八牛米同一批传感器第 2 版对照。"""
import argparse
import csv
import hashlib
import json
import random
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Event

from run_paths import new_run_target

from generalization import validation_v22
from hardware_study import ROOT, fingerprint, manifest
from roads import EXPLORATORY
from torque_report import read
from v21 import simulate


def groups(row):
    return {
        "turn": row["maneuver"] in ("turn", "slalom"),
        "grade": row["kind"] in ("uphill", "downhill"),
        "steep": row["kind"] in ("uphill", "downhill") and float(row["grade_deg"]) >= 20,
        "route": row["kind"] == "route",
        "transfer": row["suite"] in ("holdout", "transfer"),
    }


def paired_blocks(rows, baseline):
    """每一块都含同一组 12 类工况。按生成器给出的块号做配对重采样。"""
    blocks = {}
    for row in rows:
        key = row["id"]
        block, index = map(int, key.split("/")[-1].split("-"))
        samples = blocks.setdefault(block, {})
        if index in samples:
            raise ValueError("随机工况重复")
        samples[index] = int(row["pass"]) - int(baseline[key]["pass"])
    if blocks.keys() != set(range(40)) or any(set(block) != set(range(12)) for block in blocks.values()):
        raise ValueError("随机组需要完整的 40 块，每块 12 场")
    delta = [sum(blocks[i].values()) for i in range(40)]
    rng = random.Random(20261221)
    draws = sorted(sum(rng.choices(delta, k=40)) for _ in range(20000))
    return dict(improved=sum(v > 0 for v in delta), regressed=sum(v < 0 for v in delta),
                net=sum(delta), interval95_cases=[draws[500], draws[19499]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", choices=("rolling-yaw", "scaled-load", "yaw", "steering", "impact",
                                          "observer", "gradient", "allocation", "pivot", "coupled"))
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--baseline", type=Path)
    group.add_argument("--independent-seed", type=int, help="按固定分布生成 480 场，重跑对照和候选")
    panel = parser.add_mutually_exclusive_group()
    panel.add_argument("--full", action="store_true", help="配合 --baseline 对比全量原清单")
    panel.add_argument("--servo-panel", action="store_true", help="配合 --baseline 对照运动、冲量、参数和混合路线")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--tmp", type=Path)
    args = parser.parse_args()
    args.exe = args.exe.resolve()
    args.out = args.out.resolve()
    if (args.jobs < 1 or not args.exe.is_file() or not new_run_target(args.out)):
        parser.error("请提供程序、正数并发量和 run 下的新目录")
    if args.baseline:
        jobs = manifest()
        baseline, digest = read(args.baseline, 8, jobs)
        if any(row.get("sensor_version") != "2" for row in baseline.values()):
            parser.error("对照须使用第 2 版光幕时钟")
        if args.servo_panel:
            suites = ("routes", "maneuvers", "impulses", "uncertainty")
            jobs = {k: cmd for k, cmd in jobs.items() if baseline[k]["suite"] in suites}
        elif not args.full:
            jobs = {k: cmd for k, cmd in jobs.items() if any(groups(baseline[k]).values())}
    else:
        if args.full or args.servo_panel:
            parser.error("--full 和 --servo-panel 仅适用于原清单")
        jobs = validation_v22(args.independent_seed)
    extra = (["--" + args.model] if args.model in ("rolling-yaw", "scaled-load")
             else ["--control-study", args.model])
    args.keep = args.impact_feedback = args.weighted_feedback = args.legacy_sensors = False
    args.hardware, args.wheel_nm = "d250", 8
    args.spec = json.loads((ROOT / "hardware.json").read_text())["d250"]
    args.spec["wheel_motor"].update(continuous=8, peak=8)
    stop = Event()

    def batch(commands, previous, name):
        def trial(key):
            return simulate((key, previous.get(key)), args, stop, commands[key])

        encoded = hashlib.sha256()
        rows = []
        with (args.out / name).open("x", newline="") as stream, ThreadPoolExecutor(args.jobs) as pool:
            for row in pool.map(trial, commands):
                if row is None:
                    continue
                if not rows:
                    writer = csv.DictWriter(stream, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                encoded.update(f'{row["id"]}\t{row["model_sha256"]}\t{row["replay_sha256"]}\n'.encode())
                rows.append(row)
        if len(rows) != len(commands):
            raise RuntimeError("结果不完整")
        return rows, encoded.hexdigest()

    args.out.mkdir(parents=True)
    candidate = {k: cmd + extra for k, cmd in jobs.items()}
    plan = dict(model=args.model, jobs=len(jobs), manifest=fingerprint(candidate))
    if not args.baseline:
        plan.update(independent_seed=args.independent_seed, baseline_manifest=fingerprint(jobs))
    (args.out / "plan.json").write_text(json.dumps(plan, indent=2) + "\n")
    if not args.baseline:
        initial, digest = batch(jobs, {}, "baseline.csv")
        baseline = {r["id"]: r for r in initial}
    plan["baseline_sha256"] = digest
    rows, checksum = batch(candidate, baseline, "cases.csv")
    results = summarize(plan, rows, baseline, checksum)
    (args.out / "summary.json").write_text(json.dumps(results, indent=2) + "\n")
    print(results["all"])


def summarize(plan, rows, baseline, checksum):
    # Compare against this chassis and timing only. Groups can overlap.
    def paired(part):
        common = [row for row in part if row["pass"] and baseline[row["id"]]["pass"]]
        result = dict(count=len(part), old=sum(baseline[row["id"]]["pass"] for row in part),
                      passed=sum(row["pass"] for row in part), shared=len(common))
        for field in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae",
                      "inside_15_fraction", "local_speed_mae", "local_yaw_mae"):
            pairs = [(float(baseline[row["id"]][field]), row[field]) for row in common
                     if baseline[row["id"]].get(field) not in (None, "") and row.get(field) is not None]
            if pairs:
                result[field] = [sum(values) / len(values) for values in zip(*pairs)]
        return result

    results = {**plan, "all": paired(rows), "evidence_sha256": checksum}
    results["end"] = [Counter(baseline[r["id"]]["end"] for r in rows),
                      Counter(r["end"] for r in rows)]
    def entry_stats(part):
        entries = [float(r["entry_mps"]) - float(baseline[r["id"]]["entry_mps"]) for r in part
                   if r.get("entry_mps") not in (None, "") and baseline[r["id"]].get("entry_mps") not in (None, "")]
        return dict(count=len(entries), max_abs_mps=max(map(abs, entries), default=None))

    results["entry"] = entry_stats(rows)
    results["nonflat_entry"] = entry_stats(r for r in rows if r["kind"] != "flat")
    for group in groups(rows[0]):
        results[group] = paired([row for row in rows if groups(row)[group]])
    if "independent_seed" in plan:
        results["paired_blocks"] = paired_blocks(rows, baseline)
    else:
        results["regular"] = paired([r for r in rows if r["suite"] not in EXPLORATORY])
        results["routes_1.2"] = paired([r for r in rows
                                        if r["suite"] == "routes" and r["target_mps"] == 1.2])
    results["gained"] = [r["id"] for r in rows if r["pass"] and not baseline[r["id"]]["pass"]]
    results["lost"] = [r["id"] for r in rows if not r["pass"] and baseline[r["id"]]["pass"]]
    results["changed"] = [r["id"] for r in rows if r["pass"] != baseline[r["id"]]["pass"]]
    return results


if __name__ == "__main__":
    main()
