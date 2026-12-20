#!/usr/bin/env python3
"""对照原始路面工况逐局重新积分，比较实际状态、光幕、控制诊断和事件。"""

import argparse
import csv
import hashlib
import json
import shlex
import shutil
import signal
import subprocess
import tempfile
import zlib
from concurrent.futures import ThreadPoolExecutor
from itertools import zip_longest
from pathlib import Path
from threading import Event

from roads import SUITES
from traces import open_trace

stop = Event()


def read(path):
    return json.loads(path.read_text())


def digest(path):
    with path.open("rb") as source:
        return hashlib.file_digest(source, "sha256").hexdigest()


def same_file(a, b):
    # 不用相同大小或摘要替代字节比较。
    with open_trace(a) as left, b.open("rb") as right:
        while True:
            block = left.read(1024 * 1024)
            if block != right.read(1024 * 1024):
                raise ValueError(f"{a.name} 不同，首次差异所在块截至字节 {left.tell()}")
            if not block:
                return


def same_plan(a, b):
    # 各次求解用时和线程周转用时可不同。其余字段按导出精度逐项对照。
    with a.open("rb") as left, b.open("rb") as right:
        header = left.readline()
        if header != right.readline():
            raise ValueError("mpc.csv 表头不同")
        names = header.strip().split(b",")
        skip = sorted([names.index(b"solve_us"), names.index(b"turnaround_us")], reverse=True)
        count = 0
        for x, y in zip_longest(left, right, fillvalue=b""):
            count += 1
            if x == y:
                continue
            first, second = x.split(b","), y.split(b",")
            if len(first) != len(names) or len(second) != len(names):
                raise ValueError(f"mpc.csv 第 {count} 个周期缺失")
            for col in skip:
                del first[col], second[col]
            if first != second:
                raise ValueError(f"mpc.csv 第 {count} 个周期的预测或动作不同")
        return count


def verify(task):
    if stop.is_set():
        return None
    binary, root, dest, fields, keep, ram = task
    suite, case, version = fields
    src, out = (p / suite / version / case for p in (root, dest))
    out.parent.mkdir(parents=True, exist_ok=True)
    scratch = tempfile.TemporaryDirectory(prefix="traybot-", dir="/dev/shm") if ram else None
    active = Path(scratch.name) / "check" if scratch else out
    cmd = [str(binary), "replay", "--run", str(src), "--verify", "--out", str(active)]
    row = {
        "suite": suite,
        "case": case,
        "version": version,
        "command": shlex.join(cmd),
        "evidence": str(out),
        "source_pass": "",
        "replay_sha256": "",
        "frames": 0,
        "mpc_cycles": 0,
        "identical": False,
        "error": "",
    }
    try:
        with (out.parent / (case + ".log")).open("x") as log:
            subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, check=True)
        rerun = active / "rerun"
        base, result = (read(folder / "metrics.json") for folder in (src, rerun))
        proof = read(active / "replay.json")
        if not (proof["pass"] and proof["first_difference"] is None and base["valid"] and result["valid"]):
            raise ValueError("原生复验不一致或缺失记录")
        for key in (
            "model_sha256",
            "replay_sha256",
            "inputs_sha256",
            "duration_s",
            "pass",
            "end",
            "ball_peak_mm",
            "ball_rms_mm",
            "speed_mae",
            "yaw_mae",
            "stop_mae",
            "peak_Nm",
            "rms_Nm",
            "counts",
            "log_frames",
            "log_drops",
            "cost",
            "road",
            "over_budget_s",
            "first_violation_s",
            "first_violation",
            "degraded_s",
            "limited_s",
            "peak",
        ):
            if base.get(key) != result.get(key):
                raise ValueError(f"指标 {key} 有差异")
        row.update(source_pass=base["pass"], replay_sha256=base["replay_sha256"], frames=proof["frames"])
        names = ("model.xml", "replay.bin", "telemetry.csv", "events.csv", "inputs.csv", "ir.csv")
        for name in names:
            same_file(src / name, rerun / name)
        row["mpc_cycles"] = same_plan(src / "mpc.csv", rerun / "mpc.csv")
        row["identical"] = True
        if not keep:
            # 只移除本次新生成且已逐项核对的重复文件。保留原始记录、复验摘要和异常现场。
            for name in (*names, "mpc.csv"):
                (rerun / name).unlink()
    except (
        OSError,
        EOFError,
        zlib.error,
        ValueError,
        LookupError,
        TypeError,
        subprocess.CalledProcessError,
    ) as exc:
        row.update(identical=False, error=str(exc))
    finally:
        if scratch:
            # 复验摘要或差异现场写回项目目录，再清理该局的内存临时目录。
            if active.exists():
                shutil.move(active, out)
            scratch.cleanup()
    return row


def completed_records(out, rows):
    """只接受已经写完且能与原始摘要、原生复验回执相互核对的记录。"""
    expected = {(r["suite"], r["case"], r["version"]): r for r in rows}
    done = {}
    for path in sorted(out.glob("journal-*.jsonl")):
        with path.open() as journal:
            for line in journal:
                if not line.endswith("\n"):
                    break
                row = json.loads(line)
                key = row["suite"], row["case"], row["version"]
                if key in done or key not in expected:
                    raise ValueError(f"{path} 复验条目重复或计划不符")
                if row["identical"]:
                    folder = Path(row["evidence"])
                    if not folder.resolve().is_relative_to(out.resolve()) or tuple(folder.parts[-3:]) != (
                        key[0],
                        key[2],
                        key[1],
                    ):
                        raise ValueError(f"{path} 回执路径不符")
                    proof = read(folder / "replay.json")
                    result = read(folder / "rerun" / "metrics.json")
                    if not (
                        result["valid"]
                        and proof["pass"]
                        and proof["first_difference"] is None
                        and proof["frames"] == row["frames"] == result["log_frames"]
                        and result["pass"] == row["source_pass"] == (expected[key]["pass"] == "True")
                        and row["replay_sha256"]
                        == expected[key]["replay_sha256"]
                        == result["replay_sha256"]
                    ):
                        raise ValueError(f"{folder} 回执、复验和原始指标不符")
                done[key] = row
    return done


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--bin", type=Path, default=Path("build/traybot"))
    p.add_argument("--jobs", type=int, default=8)
    p.add_argument("--resume", action="store_true", help="从中断的逐局回执续做，保留每次尝试")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--keep", action="store_true", help="保留重复轨迹，需再准备与原批次相当的磁盘空间")
    mode.add_argument("--ram", action="store_true", help="在 /dev/shm 暂存复验数据，保留摘要与不一致的轨迹")
    args = p.parse_args()
    if args.jobs <= 0 or not args.out.resolve().is_relative_to(Path("run").resolve()):
        p.error("必须使用正并发数及 run/ 下独立目录")
    if args.ram and (
        not Path("/dev/shm").is_dir() or shutil.disk_usage("/dev/shm").free < args.jobs * 128 * 1024**2
    ):
        p.error("/dev/shm 不存在或空间不足，每个并发需预留 128 MiB")
    plan = read(args.root / "plan.json")
    with (args.root / "summary.csv").open() as f:
        rows = list(csv.DictReader(f))
    actual = [[r["suite"], r["case"], r["version"], shlex.split(r["cmd"])] for r in rows]
    if not rows or actual != plan:
        p.error("记录缺失或与计划不符")
    keys = {k: {case.key for case in SUITES[k]()} for k in {r["suite"] for r in rows}}
    if any(v not in ("v1", "v2") or c not in keys[s] for s, c, v, _ in plan):
        p.error("工况标识异常")
    signature = {
        "source": str(args.root.resolve()),
        "binary_sha256": digest(args.bin),
        "plan_sha256": digest(args.root / "plan.json"),
        "summary_sha256": digest(args.root / "summary.csv"),
        "verifier_sha256": digest(Path(__file__)),
        "trace_reader_sha256": digest(Path(__file__).with_name("traces.py")),
        "cases_sha256": digest(Path(__file__).with_name("roads.py")),
        "keep": args.keep,
        "ram": args.ram,
    }
    job = args.out / "job.json"
    if args.resume:
        if (args.out / "summary.json").exists() or not job.exists() or read(job) != signature:
            p.error("仅可续做配置、计划、源摘要、原生程序和校验器都相同的未完成复验")
    else:
        args.out.mkdir(parents=True, exist_ok=False)
        job.write_text(json.dumps(signature, indent=2) + "\n")
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    done = completed_records(args.out, rows)
    attempt = len(list(args.out.glob("journal-*.jsonl")))
    dest = args.out / f"resume-{attempt:03d}" if attempt else args.out
    tasks = [
        (args.bin, args.root, dest, item[:3], args.keep, args.ram)
        for item in plan
        if tuple(item[:3]) not in done
    ]
    with (
        (args.out / f"journal-{attempt:03d}.jsonl").open("x") as journal,
        ThreadPoolExecutor(max_workers=args.jobs) as pool,
    ):
        for row in pool.map(verify, tasks):
            if row is not None:
                journal.write(json.dumps(row, ensure_ascii=False) + "\n")
                journal.flush()
    done = completed_records(args.out, rows)
    if len(done) != len(plan):
        print(f"已保存 {len(done)}/{len(plan)} 局回执，请使用相同命令加 --resume 继续")
        return 130
    results = [done[tuple(item[:3])] for item in plan]
    temp = args.out / f"matches-{attempt:03d}.tmp"
    with temp.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
    temp.replace(args.out / "matches.csv")
    matched = [r for r in results if r["identical"]]
    summary = {
        "trials": len(plan),
        "identical": len(matched),
        "samples": sum(r["frames"] for r in matched),
        "matched_failures": sum(not r["source_pass"] for r in matched),
        "mpc_cycles": sum(r["mpc_cycles"] for r in matched),
        "source": str(args.root),
        "binary_sha256": digest(args.bin),
        "ram": args.ram,
        "plan_sha256": digest(args.root / "plan.json"),
        "ignored_mpc_columns": ["solve_us", "turnaround_us"],
    }
    temp.write_text(json.dumps(summary, indent=2) + "\n")
    temp.replace(args.out / "summary.json")
    print(summary)
    for failed in [r for r in results if not r["identical"]][:8]:
        print(failed["suite"], failed["case"], failed["version"], failed["error"])
    return int(len(plan) != len(matched))


if __name__ == "__main__":
    raise SystemExit(main())
