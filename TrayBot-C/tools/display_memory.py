#!/usr/bin/env python3
"""配对实时仿真和相同轨迹的只读回放，量化已知记录内存与进程 RSS。"""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
import numpy as np
from run_paths import new_run_target

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties


def read(path):
    return json.loads(path.read_text())


def usage(folder, sizes, live=False):
    with (folder / "display.csv").open() as source:
        frames = list(csv.DictReader(source))
    g = read(folder / "graphics.json")
    if len(frames) < 50 or float(frames[-1]["simulation_s"]) < 40:
        raise ValueError("记录过短")
    duration = float(frames[-1]["simulation_s"])

    def values(key):
        return np.array([float(r[key]) for r in frames])

    steady = values("steady_s")
    sim = values("simulation_s")
    rss = values("rss_kib") / 1024
    written = values("frames") * sizes["frame_gap"]
    active = 0
    if live:
        info = read(folder / "metrics.json")
        if not (info["valid"] and info["log_drops"] == 0 and info["pass"]):
            raise ValueError(f"{folder} 日志不完整或工况失败")
        with (folder / "inputs.csv").open() as source:
            commands = list(csv.DictReader(source))
            inputs = np.array([int(r["t_us"]) for r in commands])
            active = sum(float(r["forward"]) != 0 or float(r["yaw"]) != 0 for r in commands)
        if len(inputs) != info["input_count"] or (np.diff(inputs) < 0).any():
            raise ValueError("输入样本数量异常或逆序")
        dt = info["duration_s"] / info["counts"]["physics"]
        written += np.rint(sim / dt) * sizes["time_sample"]
        written += np.searchsorted(inputs, np.rint(sim * 1e6), side="right") * sizes["input_entry"]
    mask = steady >= 10
    if np.any(np.diff(sim) < 0) or np.any(np.diff(steady) <= 0):
        raise ValueError("显示时序不连续")
    x, y, expected = steady[mask], rss[mask], written[mask] / 1024**2

    if len(y) < 40:
        raise ValueError("预热后不足 40 个样本，无法比较两个独立区间")

    def change(v):
        return float(np.mean(v[-20:]) - np.mean(v[:20]))

    actual, known = change(y), change(expected)
    summary = {
        "seconds": duration,
        "nonzero_commands": active,
        "driver": g["version"],
        "pipeline": g["pipeline"],
        "renderer": g["renderer"],
        "frames": g["frames"],
        "fps": g["fps"],
        "min_fps": g["min_rolling_fps"],
        "p99_ms": g["p99_ms"],
        "rss_change_MiB": actual,
        "known_record_change_MiB": known,
        "difference_MiB": actual - known,
        "warm_min_MiB": float(y.min()),
        "warm_max_MiB": float(y.max()),
        "fit_KiB_s": float(np.polyfit(x, y * 1024, 1)[0]),
        "record_fit_KiB_s": float(np.polyfit(x, expected * 1024, 1)[0]),
    }
    return summary, (x, y - y[:20].mean(), expected - expected[:20].mean())


def memory_samples(filename, index):
    with filename.open() as stream:
        rows = list(csv.reader(stream))[1:]
    values = [
        int(row[3]) for row in rows if len(row) == 5 and row[3].strip().isdigit() and row[1].strip() == str(index)
    ]
    # 每 2 s 采一次。排除启动和退出时刻以免把创建设备时的一次性占用计为运行中增长。
    if len(values) < 20:
        return None
    sample = values[5:-1]
    return min(sample), max(sample), len(sample)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--live", type=Path, required=True)
    p.add_argument("--playback", type=Path, required=True)
    p.add_argument("--sizes", type=Path, required=True)
    p.add_argument("--gpu-index", type=int, help="多卡时指定 nvidia-smi 的设备编号")
    p.add_argument("--gpu", type=Path, nargs=2)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    if not new_run_target(a.out):
        p.error("使用 run/ 下的新目录")
    sizes = read(a.sizes)
    if any(
        not isinstance(sizes[k], int) or sizes[k] <= 0 for k in ("time_sample", "input_entry", "frame_gap")
    ):
        raise ValueError("类型尺寸非法")
    live, first = usage(a.live, sizes, True)
    replay, second = usage(a.playback, sizes)
    playback = read(a.playback / "replay.json")
    if not (
        playback["pass"]
        and Path(playback["source"]).resolve() == a.live.resolve()
        and live["renderer"] == replay["renderer"]
        and live["driver"] == replay["driver"]
        and live["pipeline"] == replay["pipeline"]
        and abs(live["seconds"] - replay["seconds"]) < 1
    ):
        raise ValueError("输入轨迹、运行时长或 GPU 不一致")
    a.out.mkdir(parents=True, exist_ok=False)
    font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if font.exists():
        plt.rcParams["font.family"] = FontProperties(fname=str(font)).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(11, 6.5), layout="constrained", height_ratios=[2, 1])
    for triple, label, color in [(first, "在线", "#b45c12"), (second, "回放", "#007d76")]:
        x, y, expected = triple
        ax[0].plot(x, y, label=label + " RSS", color=color, lw=2)
        ax[0].plot(
            x,
            expected,
            label=label + " 记录量",
            color="#2d4770" if triple is first else "#7f9199",
            lw=1.5,
            ls="--",
        )
        ax[1].plot(x, y - expected, label=label, color=color, lw=1.3)
    for chart in ax:
        chart.set_ylabel("相对变化  /  MiB")
        chart.spines[["top", "right"]].set_visible(False)
        chart.grid(alpha=0.15)
        chart.legend(loc="upper left" if chart is ax[0] else "upper right", ncol=2, frameon=False)
    ax[0].set_title("同一段显示时间内的进程 RSS 与记录量", loc="left")
    ax[1].set_title("扣除逐步计时、驾驶输入和帧间隔记录后的差值", loc="left")
    ax[1].set_xlabel("单调时钟  /  s")
    fig.savefig(a.out / "memory.png", dpi=160)
    plt.close(fig)
    text = [
        "# WSL 图形内存对照",
        "",
        (
            "先实时运行带键盘输入记录的驾驶模式，再按原速只读回放同一条轨迹。两次使用相同 GPU、显示管线和地图。"
            f"驾驶输入中非零移动指令共 {live['nonzero_commands']} 条。坡道运动的实时性另按 16 s 轨迹多次测量。"
        ),
        "",
        "![常驻内存](memory.png)",
        "",
        "| 模式 | 帧数 | 平均 FPS | 最低滑动秒 | RSS 变化 MiB | 记录量变化 MiB | 两者差值 MiB |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    result = {"live": live, "playback": replay, "bytes": sizes}
    for label, r in (("在线", live), ("同轨回放", replay)):
        text.append(
            f"| {label} | {r['frames']} | {r['fps']:.2f} | {r['min_fps']} | {r['rss_change_MiB']:+.3f} | "
            f"{r['known_record_change_MiB']:+.3f} | {r['difference_MiB']:+.3f} |"
        )
    text += [
        "",
        (
            f"用相同 ABI 编译 sizeof 探针，每步 TimeSample 为 {sizes['time_sample']} 字节，"
            f"每条 InputLog::Entry 为 {sizes['input_entry']} 字节，每个帧间隔为 {sizes['frame_gap']} 字节。"
            "前两种数据在在线模式按实验时长预留容量，写入时逐步使用内存页。回放不运行控制器，也不重新收集物理计时或驾驶输入。"
        ),
        "",
        (
            "display.csv 每 30 帧记录一次进程常驻内存。忽略前 10 秒，末 20 个样本均值减最初 20 个样本均值。"
            "记录量按实测步数、输入时间戳和显示帧数计算。差值还受页粒度、容器容量、图形驱动与系统内存管理影响。"
        ),
    ]
    if a.gpu:
        index = a.gpu_index
        if index is None:
            with a.gpu[0].open() as f:
                devices = {int(row[1]) for row in csv.reader(f) if len(row) == 5 and
                           row[1].strip().isdigit() and row[2].strip() in live["renderer"]}
            if len(devices) == 1:
                index = devices.pop()
        windows = [memory_samples(path, index) for path in a.gpu]
        result["gpu_index"] = index
        if None in windows:
            result["device_MiB"] = None
            text += ["", "未能唯一匹配显卡或显存样本不足。保留进程内存和帧率测量。"]
        else:
            result["device_MiB"] = windows
            text += [
                "",
                (
                    "按约 2 s 间隔采集整张卡的显存，略去前五个及末个样本。"
                    f"在线 {windows[0][0]}～{windows[0][1]} MiB，回放 {windows[1][0]}～{windows[1][1]} MiB。"
                    "包含宿主桌面与其他应用的用量。"
                ),
            ]
    text += [
        "",
        "这组实验用于区分运行记录的增长与渲染进程的额外增长。有限时长的对照无法排除其他配置下的泄漏。",
    ]
    (a.out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    (a.out / "report.md").write_text("\n".join(text) + "\n")
    print(a.out / "report.md")


if __name__ == "__main__":
    main()
