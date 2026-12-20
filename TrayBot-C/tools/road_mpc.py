#!/usr/bin/env python3
"""独立核对不限速 V2 路测的提交、采用、保护与恢复时刻。"""

import argparse
import csv
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from road_repeat import digest, read
from traces import open_trace

STATES = ("solved", "waiting", "no_measurement", "stale", "timeout", "invalid", "no_solution")
CAUSES = ("startup", "blind", "limited", "both")
STEP_US = 10000


def check_plan(path, meta):
    """只用于同步求解。实时异步求解可能受线程截止时间影响，需要另行统计。"""
    if meta["trial"]["controller"] != "mpc" or meta["trial"]["async_mpc"]:
        raise ValueError(f"应使用不限速同步求解记录 {path}")
    if meta["mpc_sha256"] != digest(path):
        raise ValueError(f"求解记录摘要不符 {path}")
    states = Counter()
    missing = []
    pending = False
    started = False
    blend = 0.0
    with path.open() as stream:
        fields = stream.readline().strip().split(",")
        i_time, i_src, i_status, i_blend, i_sent = [
            fields.index(k) for k in ("t_us", "source_us", "status", "blend", "submitted")
        ]
        for i, line in enumerate(stream):
            values = line.split(",")
            t = int(values[i_time])
            source = int(values[i_src])
            sent = int(values[i_sent])
            status = values[i_status]
            # 同步模式下，上一拍有提交时，这一拍才可能有可用的结果。
            expected = "solved" if pending else ("stale" if started else "waiting")
            if not sent:
                expected = "no_measurement"
            blend = min(1.0, blend + 0.25) if status == "solved" else max(0.0, blend - 0.25)
            if (
                t != i * STEP_US
                or sent not in (0, 1)
                or status != expected
                or source != (t - STEP_US if pending else 0)
                or float(values[i_blend]) != blend
            ):
                raise ValueError(f"求解来源、时间或权重异常 {path} {t} {status}/{expected}")
            states[status] += 1
            if not sent:
                missing.append(t)
            started |= bool(sent)
            pending = bool(sent)
    if (
        states.total() != meta["counts"]["outer"]
        or states != Counter(meta["mpc"]["status"])
        or states["stale"] + states["no_measurement"] != meta["mpc"]["fallback"]
    ):
        raise ValueError(f"求解计数异常 {path}")
    return states, missing


def causes(path, missing):
    """逐一核对没有提交预测请求的决策拍，使用当拍测量有效位和保护标志。"""
    reasons = Counter()
    todo = set(missing)
    started = False
    with open_trace(path) as stream:
        fields = stream.readline().decode().strip().split(",")
        ix, iy, guard = [fields.index(k) for k in ("estimate_valid_x", "estimate_valid_y", "limited")]
        for line in stream:
            if not todo:
                break
            t = int(line.split(b",", 1)[0])
            if t not in todo:
                if not t % STEP_US:
                    started = True
                continue
            values = line.split(b",")
            blind = not (int(values[ix]) and int(values[iy]))
            limited = bool(int(values[guard]))
            if not blind and not limited:
                raise ValueError(f"没有请求且观测和保护标志均正常 {path} {t}")
            if not started and blind and not limited:
                reasons["startup"] += 1
            elif blind and limited:
                reasons["both"] += 1
            else:
                reasons["limited" if limited else "blind"] += 1
            todo.remove(t)
    if todo:
        raise ValueError(f"缺少遥测 {path} {min(todo)}")
    return reasons


def audit(folder):
    meta = read(folder / "metrics.json")
    states, missing = check_plan(folder / "mpc.csv", meta)
    reasons = causes(folder / "telemetry.csv", missing)
    return {
        "batch": folder.parents[2].name,
        "group": folder.parents[1].name,
        "case": folder.name,
        "passed": meta["pass"],
        "cycles": states.total(),
        **{s: states[s] for s in STATES},
        **{c: reasons[c] for c in CAUSES},
    }


def guard_example(folder, dest):
    """导出一段真实的横滚限速保护和重新提交，便于逐拍查验。"""
    low, high = 5400000, 5800000
    with (folder / "mpc.csv").open() as f:
        requested = {int(r["t_us"]): r for r in csv.DictReader(f) if low <= int(r["t_us"]) <= high}
    fields = (
        "t_us",
        "estimate_valid_x",
        "estimate_valid_y",
        "limited",
        "age_us",
        "enc_P",
        "enc_T",
        "enc_rate_P",
        "enc_rate_T",
        "est_x",
        "est_y",
        "ball_x",
        "ball_y",
    )
    plan = ("source_us", "submitted", "status", "blend", "turnaround_us")
    with open_trace(folder / "telemetry.csv") as stream, (dest / "guard.csv").open("x") as out:
        table = csv.writer(out)
        table.writerow((*fields, *plan))
        names = stream.readline().decode().strip().split(",")
        idx = [names.index(k) for k in fields]
        for line in stream:
            t = int(line.split(b",", 1)[0])
            if t > high:
                break
            if t in requested:
                values = line.decode().split(",")
                entry = requested.pop(t)
                table.writerow([*(values[i] for i in idx), *(entry[k] for k in plan)])
    if requested:
        raise ValueError("未能对齐实测数据")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("roots", nargs="+", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    a = parser.parse_args()
    if not a.out.resolve().is_relative_to(Path("run").resolve()) or a.out.exists():
        parser.error("请指定 run/ 下的新目录")
    folders = []
    for root in a.roots:
        folders.extend(root / g / v / c for g, c, v, _ in read(root / "plan.json") if v == "v2")
    if not folders or len(folders) != len(set(folders)):
        parser.error("没有 V2 记录或传入重复批次")
    a.out.mkdir(parents=True)
    with ProcessPoolExecutor(max_workers=a.jobs) as pool:
        rows = list(pool.map(audit, folders, chunksize=6))
    with (a.out / "cycles.csv").open("x") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = {}
    for group in ["all", *sorted({r["group"] for r in rows})]:
        subset = [r for r in rows if group == "all" or r["group"] == group]
        summary[group] = {
            "runs": len(subset),
            **{k: sum(r[k] for r in subset) for k in ("cycles", *STATES, *CAUSES)},
        }
    (a.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    for folder in folders:
        if folder.name == "step-10-right-v1.2" and folder.parents[1].name == "nominal":
            guard_example(folder, a.out)
            break
    print(summary["all"])


if __name__ == "__main__":
    main()
