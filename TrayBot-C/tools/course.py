"""运行 D250 同场对照，常规、挑战、边界单独计分。"""
import argparse
import csv
import hashlib
import json
import shlex
import sys
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import mean
from threading import Event

from course_cases import VERSION, cases, fingerprint
from roads import problems
from run_paths import ROOT, new_run_target
from v21 import simulate

FLAGS = dict(kind="terrain", speed="target-mps", mm="relief-mm", length="length-m",
             grade="grade-deg", side="side", start="road-start-m", yaw="yaw-radps",
             height="height-mm", lag_ms="gimbal-tau-ms", latency_ms="latency-ms",
             maneuver="maneuver", mode="mode", drop="drop", seed="seed")
METRICS = ("duration_s", "ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae",
           "max_tilt_deg", "saturation_fraction", "entry_mps", "positive_J")
FIELDS = ("id", "pass", "end", "issues", *METRICS)


def command(spec, controller):
    cmd = ["road", "--headless", "--controller", controller, "--stabilization", "recovery"]
    for key, value in spec.items():
        if key == "challenge":
            for k, v in value.items():
                cmd.extend(["--" + k.lower().replace("_", "-"), str(v)])
        elif key == "sharp":
            if value:
                cmd.append("--sharp")
        elif key == "jitter_us":
            cmd.extend(["--jitter-ms", str(value / 1000)])
        else:
            cmd.extend(["--" + FLAGS[key], str(value)])
    if spec.get("maneuver") == "brake":
        cmd.extend(["--yaw-radps", "0"])
    return cmd


def native(plan, args):
    args.hardware, args.wheel_nm = "d250", 8
    args.spec = json.loads((ROOT/"hardware.json").read_text())["d250"]
    args.legacy_sensors = args.impact_feedback = args.weighted_feedback = False
    args.keep = bool(args.case)
    stop = Event()

    def run(case):
        tier, group, index = case["id"].split("/")
        name = f"{tier}/{group}/{args.controller}/{index}"
        data = simulate((name, None), args, stop, command(case["spec"], args.controller),
                        controller=args.controller)
        if data is not None:
            data["id"] = case["id"]
        return data

    with ThreadPoolExecutor(args.jobs) as pool:
        yield from pool.map(run, plan)


def residual(plan, args):
    sys.path.insert(0, str(ROOT/"rl"))
    from evaluate import Batch, PolicyC, Sample, load_actor
    policy = load_actor(args.actor) if args.actor else None
    sample = Sample if policy is None or isinstance(policy, PolicyC) else Batch
    options = {}
    if args.gate or args.scale is not None:
        if not isinstance(policy, PolicyC):
            raise ValueError("残差门控需要 V3-C 权重")
        options = dict(gate=args.gate, scale=1. if args.scale is None else args.scale)
    for start in range(0, len(plan), args.jobs):
        part = plan[start:start+args.jobs]
        batch = sample([case["spec"] for case in part], policy, jobs=args.jobs, **options)
        batch.validate()
        for index, (case, row) in enumerate(zip(part, batch.metrics, strict=True)):
            if isinstance(policy, PolicyC):
                row["wheel_correction"] = batch.wheel_correction(index)
            issues = problems(row)
            if row["pass"] != (not issues):
                raise ValueError(f"评分不一致 {case['id']}")
            yield dict(row, id=case["id"], entry_mps=row["road"]["entry_mps"],
                       positive_J=sum(row["cost"]["positive_J"]), issues="|".join(issues))


def groups(rows):
    parts = defaultdict(list)
    for row in rows:
        tier, family, _ = row["id"].split("/")
        parts[tier].append(row)
        parts[tier+"/"+family].append(row)
    return parts


def summary(rows):
    complete = [r for r in rows if r["end"] == "time"]
    return dict(count=len(rows), passed=sum(r["pass"] for r in rows), completed=len(complete),
                terminal=dict(Counter(r["end"] for r in rows if r["end"] != "time")),
                issues=dict(Counter(k for r in rows for k in r["issues"].split("|") if k)),
                completed_mean={k: mean(r[k] for r in complete) for k in METRICS
                                if complete and all(r[k] is not None for r in complete)})


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--controller", choices=("classical", "mpc", "mpc21"), default="mpc21")
    mode.add_argument("--actor", type=Path, help="已冻结的 V3 残差权重")
    mode.add_argument("--bridge", action="store_true", help="用训练采样器复核原生 V2.1")
    attenuation = parser.add_mutually_exclusive_group()
    attenuation.add_argument("--gate", action="store_true", help="用运动预测误差调节 100 Hz 残差")
    attenuation.add_argument("--scale", type=float, help="固定比例缩放残差，范围为 0～1")
    parser.add_argument("--list", action="store_true", help="只列出清单摘要")
    parser.add_argument("--case", help="只复测指定编号，原生控制器另存轨迹与回放")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--exe", type=Path, default=ROOT/"build/traybot")
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--tmp", type=Path, help="原生程序的临时目录")
    args = parser.parse_args()
    if (args.gate or args.scale is not None) and not args.actor:
        parser.error("--gate 和 --scale 需要 --actor")
    if args.scale is not None and not 0 <= args.scale <= 1:
        parser.error("--scale 应在 0～1 之间")
    plan = cases()
    digest = fingerprint(plan)
    if args.case:
        plan = [c for c in plan if c["id"] == args.case]
        if len(plan) != 1:
            parser.error("工况编号不存在")
    if args.list:
        print(VERSION, digest, Counter(c["id"].split("/")[0] for c in plan))
        if args.case:
            print(shlex.join(["./build/traybot", *command(plan[0]["spec"], args.controller),
                              "--hardware", "d250", "--wheel-nm", "8"]))
        return
    if not new_run_target(args.out) or not 1 <= args.jobs <= 128:
        parser.error("需要 run/ 下的新目录和 1～128 个工作线程")
    args.out = args.out.resolve()
    args.exe = args.exe.resolve()
    via_rl = args.actor or args.bridge
    if not via_rl and not args.exe.is_file():
        parser.error("找不到原生程序")
    label = args.actor.name if args.actor else "bridge" if args.bridge else args.controller
    if args.gate:
        label += "/innovation-v1"
    if args.scale is not None:
        label += f"/scale-{args.scale}"
    config = dict(version=VERSION, manifest=digest, controller=label, hardware="d250",
                  wheel_nm=8, stabilization="recovery", jobs=args.jobs, single=args.case,
                  inputs={k: hashlib.sha256((ROOT/k).read_bytes()).hexdigest()
                          for k in ("traybot.json", "hardware.json", "boxes_mm.json")})
    if args.actor:
        config["actor_sha256"] = hashlib.sha256(args.actor.read_bytes()).hexdigest()
    if not via_rl:
        config["exe_sha256"] = hashlib.sha256(args.exe.read_bytes()).hexdigest()
    args.out.mkdir(parents=True)
    write_json(args.out/"plan.json", dict(config, cases=plan))
    rows = []
    source = residual if via_rl else native
    with (args.out/"metrics.jsonl").open("x") as log, (args.out/"cases.tsv").open("x") as table:
        writer = csv.DictWriter(table, fieldnames=FIELDS, delimiter="\t", lineterminator="\n",
                                extrasaction="ignore")
        writer.writeheader()
        for case, row in zip(plan, source(plan, args), strict=True):
            if row is None or row["id"] != case["id"] or not isinstance(row["pass"], bool):
                raise ValueError(f"记录无效 {case['id']}")
            print(json.dumps(row, allow_nan=False), file=log)
            writer.writerow(row)
            rows.append(row)
    report = {k: summary(v) for k, v in groups(rows).items()}
    write_json(args.out/"summary.json", dict(config, results=report))
    for k, r in report.items():
        if "/" not in k:
            print(label, k, r["passed"], "/", r["count"], "completed", r["completed"], r["terminal"])


if __name__ == "__main__":
    main()
