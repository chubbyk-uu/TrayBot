"""比较两个独立模型改动。复用 D250 八牛米同一批传感器第 2 版对照。"""
import argparse
import csv
import hashlib
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Event

from run_paths import new_run_target

from hardware_study import ROOT, fingerprint, manifest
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", choices=("rolling-yaw", "scaled-load"))
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--tmp", type=Path)
    args = parser.parse_args()
    args.exe = args.exe.resolve()
    args.out = args.out.resolve()
    if (args.jobs < 1 or not args.exe.is_file() or not new_run_target(args.out)):
        parser.error("请提供程序、正数并发量和 run 下的新目录")
    jobs = manifest()
    baseline, digest = read(args.baseline, 8, jobs)
    if any(row.get("sensor_version") != "2" for row in baseline.values()):
        parser.error("对照须使用第 2 版光幕时钟")
    jobs = {key: cmd + ["--" + args.model] for key, cmd in jobs.items()
            if any(groups(baseline[key]).values())}
    args.keep = args.impact_feedback = args.weighted_feedback = args.legacy_sensors = False
    args.hardware, args.wheel_nm = "d250", 8
    args.spec = json.loads((ROOT / "hardware.json").read_text())["d250"]
    args.spec["wheel_motor"].update(continuous=8, peak=8)
    stop = Event()

    def trial(key):
        return simulate((key, baseline[key]), args, stop, jobs[key])

    args.out.mkdir(parents=True)
    plan = dict(model=args.model, baseline_sha256=digest, jobs=len(jobs), manifest=fingerprint(jobs))
    (args.out / "plan.json").write_text(json.dumps(plan, indent=2) + "\n")
    encoded = hashlib.sha256()
    rows = []
    with (args.out / "cases.csv").open("x", newline="") as stream, ThreadPoolExecutor(args.jobs) as pool:
        for row in pool.map(trial, jobs):
            if row is None:
                continue
            if not rows:
                writer = csv.DictWriter(stream, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            encoded.update(f'{row["id"]}\t{row["model_sha256"]}\t{row["replay_sha256"]}\n'.encode())
            rows.append(row)
    if len(rows) != len(jobs):
        raise RuntimeError("结果不完整")
    # Compare against this chassis and timing only. Groups can overlap.
    def paired(part):
        common = [row for row in part if row["pass"] and baseline[row["id"]]["pass"]]
        result = dict(count=len(part), old=sum(baseline[row["id"]]["pass"] for row in part),
                      passed=sum(row["pass"] for row in part), shared=len(common))
        for field in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae"):
            pairs = [(float(baseline[row["id"]][field]), row[field]) for row in common
                     if baseline[row["id"]][field] and row[field] is not None]
            if pairs:
                result[field] = [sum(values) / len(values) for values in zip(*pairs)]
        return result

    results = {**plan, "all": paired(rows), "evidence_sha256": encoded.hexdigest()}
    for group in groups(rows[0]):
        results[group] = paired([row for row in rows if groups(row)[group]])
    results["changed"] = [r["id"] for r in rows if r["pass"] != baseline[r["id"]]["pass"]]
    (args.out / "summary.json").write_text(json.dumps(results, indent=2) + "\n")
    print(results["all"])


if __name__ == "__main__":
    main()
