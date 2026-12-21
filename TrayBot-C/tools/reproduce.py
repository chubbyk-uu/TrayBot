#!/usr/bin/env python3
"""由源码及小型清单复原已验收的单局。批量复查只保留摘要和首个差异。"""

import argparse
import csv
import hashlib
import json
import shutil
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from functools import cache
from pathlib import Path
from threading import Event, Lock

from roads import SUITES, VERSIONS, summarize

ROOT = Path(__file__).resolve().parents[1]
INDEX = ROOT / "reference/road-cases.tsv"
MODES = {
    "delivery": "recovery",
    "delivery-phase": "recovery",
    "transfer-new": "recovery",
    "release": "adaptive",
    "phase": "adaptive",
    "transfer-old": "adaptive",
}


@cache
def parameters(suite):
    return {c.key: c.flags() for c in SUITES[suite]()}


def options(name):
    batch, suite, version, case = name.split("/")
    return [
        "road",
        "--headless",
        "--controller",
        VERSIONS[version],
        "--stabilization",
        MODES[batch],
        *parameters(suite)[case],
    ]


def catalog():
    with INDEX.open() as src:
        rows = list(csv.DictReader(src, delimiter="\t"))
    data = {r["id"]: r for r in rows}
    if len(data) != 10476 or len(rows) != len(data):
        raise ValueError("v2.0.0 原始工况缺失或重复")
    return data


def compare(row, metrics):
    for field, expected in row.items():
        if field != "id" and str(metrics[field]) != expected:
            raise ValueError(f"{row['id']} {field} 与验收清单不符，期望 {expected}，实际 {metrics[field]}")


def audit(data):
    """只比较归档的输入和指标，不执行归档里的命令。"""
    seen = set()
    for batch in MODES:
        root = ROOT / "run/terrain" / batch
        for suite, case, version, command in json.loads((root / "plan.json").read_bytes()):
            name = f"{batch}/{suite}/{version}/{case}"
            if name in seen or name not in data or command[1:-2] != options(name):
                raise ValueError(f"归档参数不一致或编号重复 {name}")
            seen.add(name)
            compare(data[name], json.loads((root / suite / version / case / "metrics.json").read_bytes()))
    if seen != data.keys():
        raise ValueError(f"归档缺少 {len(data) - len(seen)} 局")
    print(f"归档与源码生成的参数、逐局清单均一致，共 {len(seen)} 局")


def simulate(row, work):
    name = row["id"]
    _, suite, version, case = name.split("/")
    target = work / "trial"
    command = [str(ROOT / "build/traybot"), *options(name), "--hardware", "base", "--legacy-sensors", "--out", str(target)]
    with (work / "console.log").open("x") as log:
        result = subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=False)
    metrics = json.loads((target / "metrics.json").read_bytes())
    if result.returncode != int(not metrics["pass"]):
        raise RuntimeError(f"异常退出 {result.returncode}")
    summarize((suite, case, version, command), metrics)
    compare(row, metrics)
    for file, key in (("model.xml", "model_sha256"), ("replay.bin", "replay_sha256")):
        if hashlib.sha256((target / file).read_bytes()).hexdigest() != row[key]:
            raise ValueError(f"{file} 内容不一致")


def verify(rows, out, jobs, ram):
    stop = Event()
    lock = Lock()

    def check(row):
        if stop.is_set():
            return None
        with tempfile.TemporaryDirectory(dir="/dev/shm" if ram else out, prefix="traybot-") as local:
            try:
                simulate(row, Path(local))
            except (KeyError, OSError, ValueError, RuntimeError) as exc:
                with lock:
                    if not stop.is_set():
                        stop.set()
                        shutil.copytree(local, out / "first_difference")
                        (out / "error.txt").write_text(f"{row['id']}\n{exc}\n")
                return None
            return row

    count = frames = failures = 0
    with (out / "matches.tsv").open("x") as log, ThreadPoolExecutor(max_workers=jobs) as pool:
        print("id\tpass\tlog_frames\treplay_sha256", file=log)
        for row in pool.map(check, rows):
            if row is None:
                continue
            count += 1
            frames += int(row["log_frames"])
            failures += int(row["pass"] == "False")
            print(row["id"], row["pass"], row["log_frames"], row["replay_sha256"], sep="\t", file=log)
    if count != len(rows):
        raise SystemExit(f"复原中断，首个差异见 {out / 'error.txt'}")
    print(f"一致 {count}/{len(rows)} 局，共 {frames} 步，其中原任务失败 {failures} 局")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    modes.add_parser("list", help="列出含关键词的编号").add_argument("keyword", nargs="?", default="")
    modes.add_parser("audit", help="核对从 Release 恢复的逐局计划和指标")
    single = modes.add_parser("run", help="恢复一局，保留全部轨迹")
    single.add_argument("name", help="清单中的完整编号")
    batch = modes.add_parser("verify", help="按编号前缀批量验证，或明确输入 all 做完整验证")
    batch.add_argument("prefix")
    batch.add_argument("--jobs", type=int, default=2)
    batch.add_argument("--ram", action="store_true", help="临时轨迹写入 /dev/shm")
    for cmd in (single, batch):
        cmd.add_argument("--out", type=Path, required=True, help="run 下未使用的输出目录")
    args = parser.parse_args()
    data = catalog()
    if args.mode == "list":
        for name, row in data.items():
            if args.keyword in name:
                print(name, row["pass"], row["end"], sep="\t")
        return
    if args.mode == "audit":
        audit(data)
        return
    if args.mode == "run":
        if args.name not in data:
            parser.error("未找到该编号，请用 list 查询")
    else:
        rows = [r for name, r in data.items() if args.prefix == "all" or name.startswith(args.prefix)]
        if not args.prefix or not rows or args.jobs < 1:
            parser.error("需要有效的编号前缀和正数并发量")
    out = args.out.resolve()
    if (ROOT / "run").resolve() not in out.parents or out.exists():
        parser.error("请指定工程 run 下未使用的输出目录")
    if not (ROOT / "build/traybot").is_file():
        parser.error("请先构建 build/traybot")
    out.mkdir(parents=True)
    if args.mode == "run":
        row = data[args.name]
        simulate(row, out)
        print(f"复原一致，原判定 pass={row['pass']}，结束原因 {row['end']}，轨迹在 {out / 'trial'}")
    else:
        verify(rows, out, args.jobs, args.ram)


if __name__ == "__main__":
    main()
