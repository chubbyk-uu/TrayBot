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
from threading import Event

from reproduce import MODES, ROOT, catalog, options
from roads import EXPLORATORY, summarize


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


def simulate(item, args, stop, command=None):
    if stop.is_set():
        return None
    name, original = item
    _, suite, _, case = name.split("/")
    cmd = list(command) if command is not None else options(name)
    cmd[3] = "mpc21"
    dest = args.out / name
    with tempfile.TemporaryDirectory(dir=args.tmp) as work:
        target = Path(work) / "trial"
        try:
            ret = subprocess.run([args.exe, *cmd, "--out", target], cwd=ROOT)
            m = json.loads((target / "metrics.json").read_bytes())
            if ret.returncode != int(not m["pass"]) or m["trial"]["controller"] != "mpc21":
                raise ValueError("退出码或控制器错误")
            row = summarize((suite, case, "mpc21", cmd), m)
            for file, key in (("model.xml", "model_sha256"), ("replay.bin", "replay_sha256")):
                if hashlib.sha256((target / file).read_bytes()).hexdigest() != row[key]:
                    raise ValueError(f"{file} 记录校验失败")
            if original is not None and row["model_sha256"] != original["model_sha256"]:
                raise ValueError("模型与基线不同")
        except Exception:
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
    parser.add_argument("--verify", action="store_true", help="核对 V2.1 逐局轨迹摘要")
    parser.add_argument("--keep", action="store_true", help="保留指定局的完整轨迹")
    parser.add_argument("--case", action="append", help="reference/road-cases.tsv 中的 V2 recovery id")
    args = parser.parse_args()
    args.out = args.out.resolve()
    if (ROOT / "run").resolve() not in args.out.parents or args.out.exists():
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
