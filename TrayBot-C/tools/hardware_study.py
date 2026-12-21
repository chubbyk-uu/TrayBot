"""用 V2.1 工况比较底盘和轮端额定值，保持跟踪、地面、种子与评分不变。"""
import argparse
import csv
import hashlib
import json
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import mean
from threading import Event

from run_paths import new_run_target

from generalization import fingerprint
from reproduce import ROOT, options
from roads import EXPLORATORY
from v21 import cases, simulate


def manifest():
    jobs = {k: options(k) for k in cases()}
    for cmd in jobs.values():
        cmd[3] = "mpc21"
    return jobs


def matched_depths(jobs):
    """每组必须含原来的 6 档深度，除槽深参数外，完整命令逐项相同。"""
    groups = defaultdict(dict)
    for key, cmd in jobs.items():
        if cmd[cmd.index("--terrain") + 1] != "groove":
            continue
        args = cmd.copy()
        i = args.index("--relief-mm") + 1
        depth, args[i] = float(args[i]), "*"
        signature = (key.split("/")[1], *args)
        if depth in groups[signature]:
            raise ValueError("重复的沟槽条件")
        groups[signature][depth] = key
    return {k: depth for group in groups.values() if group.keys() == {5, 10, 20, 30, 50, 80}
            for depth, k in group.items()}


def report(rows, baseline):
    def stats(part):
        common = [r for r in part if r["pass"] and baseline[r["id"]]["pass"] == "True"]
        old = sum(baseline[r["id"]]["pass"] == "True" for r in part)
        passed = sum(r["pass"] for r in part)
        v = dict(count=len(part), passed=passed, end=Counter(r["end"] for r in part),
                 old=old, gained=passed-len(common), lost=old-len(common), shared=len(common))
        for k in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae"):
            shared = [r for r in common if baseline[r["id"]][k] != "" and r[k] is not None]
            if shared:
                v[k] = [mean(float(baseline[r["id"]][k]) for r in shared),
                        mean(r[k] for r in shared)]
        return v

    out = {"all": stats(rows)}
    for field in ("kind", "suite", "side"):
        out[field] = {v: stats([r for r in rows if r[field] == v])
                      for v in sorted({r[field] for r in rows})}
    out["regular"] = stats([r for r in rows if r["suite"] not in EXPLORATORY])
    out["routes_1.2"] = stats([r for r in rows if r["suite"] == "routes" and r["target_mps"] == 1.2])
    out["ground"] = Counter(r["ground_geom"] for r in rows if r["end"] == "fallen")
    depths = matched_depths(manifest())
    out["matched_depth_mm"] = {
        int(d): stats([r for r in rows if depths.get(r["id"]) == d])
        for d in sorted(set(depths.values()))}
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--group", choices=("original", "depths"), default="original")
    p.add_argument("--hardware", default="d250", help="默认 d250，base 复跑原车")
    p.add_argument("--wheel-nm", type=int, choices=(6, 7, 8), help="D250 单轮连续力矩")
    p.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    p.add_argument("--jobs", type=int, default=8)
    p.add_argument("--tmp", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--list", action="store_true")
    p.add_argument("--legacy-sensors", action="store_true", help="复现 51c386f 的光幕调度和随机序列")
    args = p.parse_args()
    catalog = json.loads((ROOT / "hardware.json").read_text())
    if args.hardware == "base":
        args.hardware = None
    if args.hardware is not None and args.hardware not in catalog:
        p.error("没有这套机械配置")
    args.spec = catalog.get(args.hardware, {})
    if args.wheel_nm:
        if args.hardware != "d250":
            p.error("只有 D250 支持 --wheel-nm")
        args.spec["wheel_motor"].update(continuous=args.wheel_nm, peak=args.wheel_nm)
    c = json.loads((ROOT / "traybot.json").read_text()) | args.spec
    gap = c["drive_pack"]["bottom_mm"] - c.get("axle_case", {}).get("size_mm", [0, 0, 0])[2]
    jobs = manifest()
    with (ROOT / "reference/v21-road.tsv").open() as f:
        baseline = {r["id"]: r for r in csv.DictReader(f, delimiter="\t")}
    if baseline.keys() != jobs.keys():
        p.error("基线缺失")
    if args.group == "depths":
        depths = matched_depths(jobs)
        jobs = {k: cmd for k, cmd in jobs.items() if k in depths}
    identity = dict(sensor_version=1 if args.legacy_sensors else 2, hardware=args.hardware, spec=args.spec, clearance_mm=gap,
                    diameter_mm=round(2000*c["wheel_radius"], 8),
                    group=args.group, jobs=len(jobs), manifest=fingerprint(jobs))
    if args.list:
        print(json.dumps(identity))
        return
    if not (new_run_target(args.out) and args.jobs > 0 and args.exe.is_file()):
        p.error("指定原生程序、正数并发量和 run 下的新目录")
    args.exe = args.exe.resolve()
    args.keep = args.impact_feedback = args.weighted_feedback = False
    stop = Event()
    args.out.mkdir(parents=True)
    (args.out / "plan.json").write_text(json.dumps(identity, indent=2) + "\n")

    def trial(item):
        k, cmd = item
        # The new chassis changes the XML. simulate verifies the recorded hashes
        # for the actual model and replay of every trial.
        r = simulate((k, None), args, stop, cmd)
        if r and not args.hardware and args.legacy_sensors:
            if r["replay_sha256"] != baseline[k]["replay_sha256"] or str(r["pass"]) != baseline[k]["pass"]:
                raise ValueError("原版回放不一致 " + k)
        return r

    rows = []
    digest = hashlib.sha256()
    with (args.out / "cases.csv").open("x", newline="") as out, ThreadPoolExecutor(args.jobs) as pool:
        for row in pool.map(trial, jobs.items()):
            if row is None:
                continue
            if not rows:
                writer = csv.DictWriter(out, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            digest.update(f'{row["id"]}\t{row["model_sha256"]}\t{row["replay_sha256"]}\n'.encode())
            rows.append(row)
    if len(rows) != len(jobs):
        raise RuntimeError("结果不完整")
    result = {**identity, "evidence_sha256": digest.hexdigest(), **report(rows, baseline)}
    (args.out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result["all"])


if __name__ == "__main__":
    main()
