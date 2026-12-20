#!/usr/bin/env python3
"""核对原生性能基准和可选的时钟与长时间显示实验。"""

import argparse
import csv
import json
from pathlib import Path
from statistics import mean


def read(path):
    return json.loads(path.read_text())


def check(test, detail):
    if not test:
        raise ValueError(f"性能核验失败，{detail}")


def aggregate(root, name):
    bench = read(root / name / "bench.json")
    check(bench["pass"], name)
    for mode in ("compute", "record", "gui"):
        jobs = bench[mode]["jobs"]
        check(len(jobs) == 5 and all(j["valid"] and j["pass"] for j in jobs), f"{name} {mode}")
        if mode != "compute":
            check(
                all(j["log_drops"] == 0 and j["log_frames"] == j["counts"]["physics"] for j in jobs), name
            )
    jobs = bench["gui"]["jobs"]
    if name.startswith("pit-"):
        for j in jobs:
            road = j["road"]
            check(
                (road["kind"], road["side"], road["amplitude_m"], road["target_mps"])
                == ("pit", "left", 0.04, 3.0)
                and j["trial"]["stabilization"] == "recovery",
                name,
            )
    images = [j["graphics"] for j in jobs]
    check(len({j["replay_sha256"] for mode in ("record", "gui") for j in bench[mode]["jobs"]}) == 1, name)
    check(
        all(
            j["identical"]
            and j["realtime_pass"]
            and abs(j["rtf"] - 1) <= 0.01
            and j["fps"] >= 30
            and j["graphics"]["min_rolling_fps"] >= 30
            and j["frame_drops"] == 0
            for j in jobs
        ),
        name,
    )
    check(len({s["renderer"] for s in images}) == 1, name)
    detail = {
        "test": name,
        "compute": bench["compute"]["mean_rtf"],
        "record": bench["record"]["mean_rtf"],
        "rtf": mean(j["rtf"] for j in jobs),
        "max_deviation": max(abs(j["rtf"] - 1) for j in jobs),
        "fps": mean(j["fps"] for j in jobs),
        "min_fps": min(g["min_rolling_fps"] for g in images),
        "p99_ms": max(g["p99_ms"] for g in images),
        "max_gap_ms": 1000 * max(g["max_frame_gap_s"] for g in images),
        "identical": sum(j["identical"] for j in jobs),
        "renderer": images[0]["renderer"],
        "version": images[0]["version"],
        "pipeline": images[0]["pipeline"],
    }
    if name.endswith("-v2"):
        plans = [j["mpc"]["status"] for j in jobs]
        detail.update({k: sum(plan[k] for plan in plans) for k in plans[0]})
    return detail


def timings(root, rows):
    output = []
    for result in rows:
        data = read(root / result["test"] / "bench.json")
        for mode in ("compute", "record", "gui"):
            jobs = data[mode]["jobs"]
            ident = {"test": result["test"], "mode": mode, "repeats": len(jobs)}
            ident.update(
                {
                    field: mean(j[field] for j in jobs)
                    for field in ("cpu_percent", "rtf", "steps_s", "compute_rtf", "sleep_s")
                }
            )
            ident["log_drops"] = sum(j.get("log_drops", 0) for j in jobs)
            ident["fps"] = mean(j["fps"] for j in jobs) if mode == "gui" else ""
            for metric in jobs[0]["timings_us"]:
                samples = [j["timings_us"][metric] for j in jobs]
                record = dict(ident, part=metric, calls=sum(s["calls"] for s in samples))
                record.update({k + "_us": mean(s[k] for s in samples) for k in ("p50", "p95", "p99")})
                record["max_us"] = max(s["max"] for s in samples)
                output.append(record)
    with (root / "timings.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=output[0])
        writer.writeheader()
        writer.writerows(output)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bench", type=Path)
    p.add_argument("--clock", type=Path, help="注入三秒回拨的 GUI demo 目录")
    p.add_argument("--soak", type=Path, help="长时间窗口目录")
    p.add_argument("--device-csv", type=Path, help="nvidia-smi 整卡采样")
    a = p.parse_args()
    if not a.bench.resolve().is_relative_to(Path("run").resolve()):
        p.error("指定 run/ 下的基准目录")
    rows = [aggregate(a.bench, label) for label in ("flat-v1", "flat-v2", "route-v1", "route-v2")]
    impact = any((a.bench / label).exists() for label in ("pit-v1", "pit-v2"))
    if impact:
        rows.extend(aggregate(a.bench, label) for label in ("pit-v1", "pit-v2"))
    example = rows[0]
    check(
        all(r["renderer"] == example["renderer"] and r["version"] == example["version"] for r in rows),
        "渲染器发生变化",
    )
    report = [
        "# 窗口与实时率",
        "",
        f"实际 OpenGL 设备为 {example['renderer']}。驱动 {example['version']}，管线 {example['pipeline']}。",
        "",
        (
            "每版平地与 8° 连续颠簸各跑三种模式。每种预热一局，测量五局，每局 16 s。"
            "计算和记录为不限速的实时倍率，窗口实时倍率目标 1 ± 1%。平均帧率与最低滑动秒均要求达到 30 FPS。"
            "P99 和最长间隔分别取五局中的最大值，单位 ms。"
        ),
        "",
        "| 工况 | 计算 | 记录 | 窗口 | 平均 FPS | 最低滑动秒 | P99 | 最长间隔 | 回放一致 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    names = ("平地 V1", "平地 V2", "坡道颠簸 V1", "坡道颠簸 V2")
    if impact:
        names += ("单轮过坑 V1", "单轮过坑 V2")
        report.insert(4, "另测高速单轮过坑。左轮以 3 m/s 目标速度通过 40 mm 深的凹坑，启用恢复控制。\n")
    for title, r in zip(names, rows):
        report.append(
            f"| {title} | {r['compute']:.2f} | {r['record']:.2f} | {r['rtf']:.6f} | "
            f"{r['fps']:.2f} | {r['min_fps']} | {r['p99_ms']:.2f} | {r['max_gap_ms']:.2f} | {r['identical']}/5 |"
        )
    report.extend(
        [
            "",
            (
                "每组五局窗口与五局无窗口全记录的回放摘要相同，记录无丢失，快照队列无丢帧。"
                "同一展示周期内的多份仿真快照会合并。帧率按程序完成交换的单调时钟测量，不能据此测定显示器的实际扫描或输入延迟。"
            ),
        ]
    )
    timings(a.bench, rows)
    report.extend(
        [
            "",
            (
                "[分项计时](timings.csv) 包括感知、估计、控制、物理、整步与 V2 求解，"
                "P50、P95、P99 取每局分位数的平均，最大值取五局最大耗时，单位 µs。"
                "进程 CPU 100% 对应一个逻辑核。compute_rtf 扣除休眠，rtf 包含休眠。"
            ),
        ]
    )
    for title, r in zip(names, rows):
        if "solved" in r:
            report.extend(
                [
                    "",
                    (
                        f"{title} 五局中，采用 {r['solved']} 次解，超时 {r['timeout']}，过期 {r['stale']}，"
                        f"无效或无解 {r['invalid'] + r['no_solution']}。另有首次等待 {r['waiting']} 次，缺测或保护 {r['no_measurement']} 次。"
                    ),
                ]
            )
    if a.clock:
        g = read(a.clock / "graphics.json")
        m = read(a.clock / "metrics.json")
        check(
            2.95 < g["max_clock_skew_s"] < 3.05 and abs(m["rtf"] - 1) <= 0.01 and m["valid"] and m["pass"],
            "时钟注入",
        )
        check(
            m["replay_sha256"]
            == read(a.bench / "route-v2" / "bench.json")["gui"]["jobs"][0]["replay_sha256"],
            "时钟回放",
        )
        report.extend(
            [
                "",
                "## 墙钟回拨",
                "",
                (
                    f"仅在本次进程注入 CLOCK_REALTIME 后退 3 秒，测得最大偏差 {g['max_clock_skew_s']:.6f} s。"
                    f"窗口实时倍率 {m['rtf']:.6f}，平均 {g['fps']:.2f} FPS，最低滑动秒 {g['min_rolling_fps']} 帧。"
                    "同一路线与正常时钟的回放摘要一致。主机时钟未修改。"
                ),
            ]
        )
    if a.soak:
        g = read(a.soak / "graphics.json")
        m = read(a.soak / "metrics.json")
        with (a.soak / "display.csv").open() as f:
            series = [r for r in csv.DictReader(f) if float(r["steady_s"]) >= 10]
        rss = [int(r["rss_kib"]) / 1024 for r in series]
        check(m["valid"] and m["pass"] and m["log_drops"] == 0 and len(series) > 30, "长时间运行")
        span = mean(rss[-20:]) - mean(rss[:20])
        report.extend(
            [
                "",
                "## 连续显示",
                "",
                (
                    f"键盘驾驶模式、8° 连续颠簸地图，持续 {m['duration_s']:.1f} s。"
                    f"实时倍率 {m['rtf']:.6f}，完成 {g['frames']} 帧，平均 {g['fps']:.2f} FPS，最低滑动秒 {g['min_rolling_fps']} 帧。"
                    f"排除启动 10 s 后，进程 RSS 范围 {min(rss):.2f}～{max(rss):.2f} MiB，末 20 个样本均值减前 20 个样本均值为 {span:+.2f} MiB。"
                ),
            ]
        )
        if a.device_csv:
            with a.device_csv.open() as f:
                device = list(csv.reader(f))[1:]
            memory = [
                int(row[3])
                for row in device
                if len(row) == 5 and row[3].strip().isdigit() and row[1].strip() == "0"
            ]
            if len(memory) > 20:
                report.extend(
                    [
                        "",
                        (
                            f"同期整卡显存占用采样 {len(memory)} 次，范围 {min(memory)}～{max(memory)} MiB。"
                            "统计包含 Windows 和其他应用，不能归因于单一窗口。"
                        ),
                    ]
                )
        report.extend(
            ["", "有限时长测试只能说明本轮的观测结果，未覆盖长时间休眠、注销、驱动重置或所有 Mesa 版本。"]
        )
    (a.bench / "report.md").write_text("\n".join(report) + "\n")
    (a.bench / "summary.json").write_text(json.dumps(rows, indent=2) + "\n")
    print(a.bench / "report.md", sum(r["identical"] for r in rows), "GPU trials")


if __name__ == "__main__":
    main()
