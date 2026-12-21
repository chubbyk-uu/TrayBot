"""在相同的 V2 recovery 工况上重新积分 V2.1，逐局核对并保留紧凑证据。"""
import argparse
import csv
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import mean
from threading import Event, Lock

from run_paths import new_run_target

from reproduce import MODES, ROOT, catalog, options
from roads import EXPLORATORY, summarize

_failure_lock = Lock()


def cases():
    return {
        key: row
        for key, row in catalog().items()
        if "/v2/" in key and MODES[key.split("/")[0]] == "recovery"
    }


FIELDS = [
    "id", "v2", "pass", "end", "issues", "log_frames", "ball_rms_mm", "ball_peak_mm",
    "local_ball_rms_mm", "speed_mae", "yaw_mae", "stop_mae", "max_tilt_deg", "replay_sha256",
]


def evidence(rows, folder):
    with (folder / "evidence.tsv").open("x", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=FIELDS, extrasaction="ignore", delimiter="\t",
                                lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def simulate(item, args, stop, command=None, *, controller="mpc21"):
    if stop.is_set():
        return None
    name, original = item
    _, suite, _, case = name.split("/")
    cmd = list(command) if command is not None else options(name)
    cmd[3] = controller
    if args.impact_feedback:
        cmd.append("--impact-feedback")
    if args.weighted_feedback:
        cmd.append("--weighted-feedback")
    hardware = getattr(args, "hardware", None)
    if hardware:
        cmd.extend(["--hardware", hardware])
    if getattr(args, "wheel_nm", None):
        cmd.extend(["--wheel-nm", str(args.wheel_nm)])
    dest = args.out / name
    with tempfile.TemporaryDirectory(dir=args.tmp) as work:
        target = Path(work) / "trial"
        try:
            # Historical manifests keep their original command fingerprints.
            legacy = [] if hardware else ["--hardware", "base"]
            use_legacy = getattr(args, "legacy_sensors", True)
            if use_legacy:
                legacy.append("--legacy-sensors")
            with (Path(work) / "console.log").open("w") as log:
                ret = subprocess.run([args.exe, *cmd, *legacy, "--out", target], cwd=ROOT,
                                     stdout=log, stderr=subprocess.STDOUT)
            m = json.loads((target / "metrics.json").read_bytes())
            if ret.returncode != int(not m["pass"]) or m["trial"]["controller"] != controller:
                raise ValueError("退出码或控制器错误")
            if (m["trial"].get("impact_feedback", False) != args.impact_feedback or
                    m["trial"].get("weighted_feedback", False) != args.weighted_feedback):
                raise ValueError("冲击反馈配置与试验计划不同")
            requested = cmd[cmd.index("--control-study")+1] if "--control-study" in cmd else None
            if m["trial"].get("control_study") != requested:
                raise ValueError("控制试验与计划不符")
            for option in ("rolling-yaw", "scaled-load"):
                if m["trial"].get(option.replace("-", "_"), False) != ("--" + option in cmd):
                    raise ValueError("模型开关与试验计划不同")
            if m["trial"].get("sensor_version", 1) != (1 if use_legacy else 2):
                raise ValueError("传感器版本与试验计划不同")
            if m["trial"].get("hardware") != hardware:
                raise ValueError("机械配置与试验计划不同")
            rating = 4.
            if hardware:
                config = json.loads((target / "manifest.json").read_bytes())["config"]
                if any(config[k] != value for k, value in args.spec.items()):
                    raise ValueError("实测模型与冻结的硬件参数不同")
                rating = args.spec.get("wheel_motor", {}).get("continuous", 4.)
                if m["trial"]["continuous_Nm"] != [rating, rating, 4., 4.]:
                    raise ValueError("连续力矩与机械方案不同")
            row = summarize((suite, case, "mpc21", cmd), m, wheel_limit=rating)
            if hasattr(args, "legacy_sensors"):
                row["sensor_version"] = m["trial"].get("sensor_version", 1)
            if getattr(args, "wheel_nm", None):
                for field in ("contact_slip_rms_mps", "wheel_drive_peak_W",
                              "wheel_brake_peak_W", "net_wheel_brake_peak_W"):
                    row[field] = m[field]
                row["wheel_drive_J"] = sum(m["cost"]["positive_J"][:2])
                row["wheel_brake_J"] = -sum(m["cost"]["negative_J"][:2])
            for file, key in (("model.xml", "model_sha256"), ("replay.bin", "replay_sha256")):
                if hashlib.sha256((target / file).read_bytes()).hexdigest() != row[key]:
                    raise ValueError(f"{file} 记录校验失败")
            if original is not None and row["model_sha256"] != original["model_sha256"]:
                raise ValueError("模型与基线不同")
        except Exception:
            with _failure_lock:
                if not stop.is_set():
                    stop.set()
                    shutil.copytree(work, dest)
            raise
        if args.keep:
            shutil.copytree(target, dest)
        return dict(id=name, v2=original["pass"] if original is not None else "", log_frames=m["log_frames"], **row)


def report(rows):
    groups = {
        "all": rows,
        "regular": [r for r in rows if r["suite"] not in EXPLORATORY],
        "routes_1.2": [r for r in rows if r["suite"] == "routes" and r["target_mps"] == 1.2],
    }
    groups.update({suite: [r for r in rows if r["suite"] == suite]
                   for suite in sorted({r["suite"] for r in rows})})
    return {
        group: dict(
            cases=len(part),
            passed=sum(r["pass"] for r in part),
            gained=sum(r["pass"] and r["v2"] == "False" for r in part),
            lost=sum(not r["pass"] and r["v2"] == "True" for r in part),
            steps=sum(r["log_frames"] for r in part),
            rms_mm=mean(r["ball_rms_mm"] for r in part),
            peak_mm=max(r["ball_peak_mm"] for r in part),
            local_mm=mean(r["local_ball_rms_mm"] for r in part) if group == "routes_1.2" else None,
        )
        for group, part in groups.items() if part
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    parser.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1))
    parser.add_argument("--tmp", type=Path)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--impact-feedback", action="store_true", help="评估附加俯仰反馈，保持原评分")
    modes.add_argument("--weighted-feedback", action="store_true", help="按负载与球偏移调节附加反馈")
    modes.add_argument("--verify", action="store_true", help="核对 V2.1 逐局轨迹摘要")
    parser.add_argument("--keep", action="store_true", help="保留指定局的完整轨迹")
    parser.add_argument("--case", action="append", help="reference/road-cases.tsv 中的 V2 recovery id")
    args = parser.parse_args()
    args.out = args.out.resolve()
    if not new_run_target(args.out):
        parser.error("请指定工程 run 下未使用的输出目录")
    args.exe = args.exe.resolve()
    if not args.exe.is_file():
        parser.error("请先构建 traybot")
    if args.tmp:
        args.tmp = args.tmp.resolve()
    data = cases()
    if len(data) != 2619 or args.jobs < 1 or (args.keep and not args.case):
        parser.error("检查基线数量、并发数和保留范围")
    if args.case:
        if not set(args.case).issubset(data):
            parser.error("未找到该 V2 recovery 编号")
        data = {key: data[key] for key in args.case}
    args.out.mkdir(parents=True)
    rows = []
    stop = Event()
    with (args.out / "cases.csv").open("x", newline="") as out, ThreadPoolExecutor(args.jobs) as pool:
        for row in pool.map(lambda item: simulate(item, args, stop), data.items()):
            if row is None:
                continue
            if not rows:
                writer = csv.DictWriter(out, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            rows.append(row)
    evidence(rows, args.out)
    if args.verify:
        with (ROOT / "reference/v21-road.tsv").open() as src:
            expected = {r["id"]: r for r in csv.DictReader(src, delimiter="\t")}
        with (args.out / "evidence.tsv").open() as src:
            for row in csv.DictReader(src, delimiter="\t"):
                if expected.get(row["id"]) != row:
                    raise SystemExit(f"与 V2.1 清单不一致 {row['id']}")
    totals = report(rows)
    (args.out / "summary.json").write_text(json.dumps(totals, indent=2) + "\n")
    print(totals["all"])
    if totals.get("regular", {}).get("lost"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
