#!/usr/bin/env python3
"""用指定 GLFW 进程的键盘输入运行两分钟连续动作，保留每次真实输入和复验。"""

import argparse
import csv
import json
import shutil
import subprocess
import time
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from road_repeat import digest, read, same_file, same_plan

# 时间为发现目标窗口后的单调时钟秒数。大小写分别表示放开和按下。
KEYS = [
    (2, "w"),
    (5, "a"),
    (15.47, "A"),
    (17, "d"),
    (27.47, "D"),
    (29, "W"),
    (34, "s"),
    (37, "a"),
    (47.47, "A"),
    (49, "d"),
    (59.47, "D"),
    (61, "S"),
    (66, "w"),
    (69, "a"),
    (72, "A"),
    (73, "d"),
    (76, "D"),
    (77, "a"),
    (80, "A"),
    (81, "d"),
    (84, "D"),
    (85, "a"),
    (88, "A"),
    (89, "d"),
    (92, "D"),
    (93, "W"),
    (98, "s"),
    (101, "d"),
    (105, "D"),
    (107, "a"),
    (111, "A"),
    (114, "S"),
]
SECONDS = 120
CONTROLLERS = {"v1": "classical", "v2": "mpc"}


def window_of(process):
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline and process.poll() is None:
        found = subprocess.run(
            ["xdotool", "search", "--all", "--onlyvisible", "--pid", str(process.pid), "--name", "TrayBot"],
            stdout=subprocess.PIPE,
            text=True,
            check=False,
        )
        if found.returncode == 0 and len(found.stdout.split()) == 1:
            return found.stdout.strip()
        time.sleep(0.1)
    raise RuntimeError("未找到唯一的 TrayBot 窗口")


@contextmanager
def device_usage(folder):
    """与 display-test.sh 共用整卡采样格式。无 nvidia-smi 时仍测进程 RSS。"""
    query = shutil.which("nvidia-smi")
    if not query or subprocess.run([query, "-L"], capture_output=True, check=False).returncode:
        yield
        return
    args = [
        query,
        "--query-gpu=timestamp,index,name,memory.used,utilization.gpu",
        "--format=csv,nounits",
        "-l",
        "2",
    ]
    with (
        folder.with_name(folder.name + "-device.csv").open("x") as log,
        subprocess.Popen(args, stdout=log) as process,
    ):
        try:
            yield
        finally:
            if process.poll() is None:
                process.terminate()


def version_label(version):
    return "V2.1" if version == "v21" else version.upper()


def drive(gui, controller, folder, *, seconds=SECONDS, keys=KEYS, options=(), hardware="d250"):
    args = [
        gui,
        "drive",
        "--hardware",
        hardware,
        "--input",
        "keyboard",
        "--duration-s",
        str(seconds),
        "--controller",
        controller,
        *options,
        "--out",
        folder,
    ]
    with folder.with_suffix(".log").open("x") as log, device_usage(folder):
        process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
        try:
            window = window_of(process)
            start = time.monotonic()
            for t, key in keys:
                time.sleep(max(0, start + t - time.monotonic()))
                owner = int(subprocess.check_output(["xdotool", "getwindowpid", window]))
                if process.poll() is not None or owner != process.pid:
                    raise RuntimeError("目标窗口改变，停止输入")
                action = "keydown" if key.islower() else "keyup"
                subprocess.run(["xdotool", action, "--window", window, key.lower()], check=True)
            if process.wait(timeout=30) != 0:
                raise RuntimeError(f"{folder} 运行失败")
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=10)


def verify(binary, folder, target):
    with target.with_suffix(".log").open("x") as log:
        subprocess.run(
            [binary, "replay", "--headless", "--run", folder, "--verify", "--out", target],
            check=True,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    result = read(target / "replay.json")
    if not result["pass"] or result["first_difference"] is not None:
        raise ValueError(f"回放不一致 {folder}")
    for item in ("replay.bin", "telemetry.csv", "inputs.csv", "events.csv", "ir.csv", "model.xml"):
        same_file(folder / item, target / "rerun" / item)
    return same_plan(folder / "mpc.csv", target / "rerun/mpc.csv")


def settled(command, dt, seconds):
    """从每一次该轴指令变化时重新计时。"""
    ticks = np.arange(len(command))
    changed = np.r_[True, command[1:] != command[:-1]]
    return ticks - np.maximum.accumulate(ticks * changed) >= round(seconds / dt)


def measure(folder, *, seconds=SECONDS, commands=KEYS):
    from road_report import BALL, FRAME_DOUBLES

    m = read(folder / "metrics.json")
    if not (
        m["valid"]
        and m["pass"]
        and m["end"] == "time"
        and m["duration_s"] == seconds
        and not m["command_drops"]
        and not m["log_drops"]
    ):
        raise ValueError(f"未跑满或记录丢失 {folder}")
    path = folder / "replay.bin"
    with path.open("rb") as file:
        if file.read(8) != b"TBV1REP1" or digest(path) != m["replay_sha256"]:
            raise ValueError(f"回放标识或摘要不符 {folder}")
    trace = np.memmap(path, mode="r", dtype="=f8", offset=8).reshape(-1, FRAME_DOUBLES)
    dt = trace[0, 0]
    if (
        not np.isfinite(trace[:, [0, 1, 2, 43, 44, 54, 55, 56, 57]]).all()
        or dt != 0.001
        or len(trace) != round(seconds / dt)
        or not np.allclose(np.diff(trace[:, 0]), dt, rtol=0, atol=1e-10)
    ):
        raise ValueError("原始时间序列错误")
    cmd = trace[:, 56:58]
    changed = np.any(np.diff(cmd, axis=0, prepend=np.zeros((1, 2))) != 0, axis=1)
    applied = cmd[changed]
    keys = set()
    expected = []
    for _, key in commands:
        if key.islower():
            keys.add(key)
        else:
            keys.remove(key.lower())
        expected.append([1.2 * (("w" in keys) - ("s" in keys)), 0.6 * (("a" in keys) - ("d" in keys))])
    if not np.array_equal(applied, expected):
        raise ValueError(f"输入未完整抵达 {folder}")
    radius = np.linalg.norm(trace[:, BALL], axis=1) * 1000
    if (
        abs(np.sqrt(np.mean(radius**2)) - m["ball_rms_mm"]) > 1e-7
        or abs(radius.max() - m["ball_peak_mm"]) > 1e-7
    ):
        raise ValueError("球距校验失败")
    stats = {
        "distance_m": float(np.sum(np.linalg.norm(np.diff(trace[:, 1:3], axis=0), axis=1))),
        "steps": len(trace),
        "changes": len(applied),
        "change_s": (trace[changed, 0] - dt).round(6).tolist(),
        "rms_mm": m["ball_rms_mm"],
        "peak_mm": m["ball_peak_mm"],
        "inside_5": float(np.mean(radius <= 5)),
        "inside_15": float(np.mean(radius <= 15)),
        "final_speed": float(np.mean(abs(trace[-1000:, 54]))),
        "peak_Nm": max(m["peak_Nm"]),
        "rtf": m["rtf"],
        "mpc": m["mpc"]["status"] if m["trial"]["controller"] in ("mpc", "mpc21") else None,
    }
    for k, col, lag in (("speed", 54, 3.0), ("yaw", 55, 1.5)):
        error = abs(trace[:, col] - trace[:, col + 2])
        mask = settled(trace[:, col + 2], dt, lag)
        stats[k + "_mae"] = float(np.mean(error))
        stats[k + "_steady_mae"] = float(np.mean(error[mask]))
        stats[k + "_steady_s"] = float(np.count_nonzero(mask) * dt)
    return stats, trace, radius


def plot(data, dest):
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties

    font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if font.exists():
        plt.rcParams["font.family"] = FontProperties(fname=str(font)).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    fig = plt.figure(figsize=(13, 7), layout="constrained")
    grid = fig.add_gridspec(3, 2, width_ratios=[1, 1.7])
    top = fig.add_subplot(grid[:, 0])
    axes = [fig.add_subplot(grid[i, 1]) for i in range(3)]
    for version, color in zip(CONTROLLERS, ("#c86921", "#057f80", "#8044ac")):
        _, a, r = data[version]
        top.plot(*a[::25, 1:3].T, lw=1.7, color=color, label=version_label(version), alpha=0.85)
        top.scatter(*a[-1, 1:3], s=46, marker="s", color=color, zorder=4)
        axes[0].plot(a[:, 0], r, color=color, lw=1.0)
        for i, col in enumerate((54, 55), start=1):
            if version == "v2":
                axes[i].plot(a[::10, 0], a[::10, col + 2], color="#819094", linestyle="--", lw=1.1)
            axes[i].plot(a[::10, 0], a[::10, col], color=color, lw=1.35)
    top.scatter(0, 0, s=48, marker="o", color="#273c49", zorder=5)
    top.set(aspect="equal", xlabel="X / m", ylabel="Y / m")
    top.set_title("轮轴中点轨迹　● 起点　■ 终点", loc="left")
    top.legend(loc="upper left")
    for ax, title in zip(axes, ("小球到盘心距离 / mm", "前进与倒车 / (m/s)", "左右转向 / (rad/s)")):
        ax.set_title(title, loc="left")
        ax.set_xlim(0, SECONDS)
    axes[0].set_ylim(bottom=0)
    axes[-1].set_xlabel("仿真时间 / s")
    for ax in (top, *axes):
        ax.grid(alpha=0.18)
        ax.spines[["top", "right"]].set_visible(False)
    fig.savefig(dest / "motion.png", dpi=150)
    plt.close(fig)


def check_window(folder, stats, controller):
    proof = read(folder.with_name(folder.name + "-verify") / "replay.json")
    meta = read(folder / "metrics.json")
    if (
        not proof["pass"]
        or proof["first_difference"] is not None
        or proof["frames"] != stats["steps"]
        or meta["trial"]["controller"] != controller
        or meta["trial"]["stabilization"] != "recovery"
    ):
        raise ValueError(f"复验失败或控制模式异常 {folder}")
    g = read(folder / "graphics.json")
    if any(k in g["renderer"].lower() for k in ("llvmpipe", "softpipe", "swrast", "software")):
        raise ValueError(f"窗口使用了软件渲染 {folder}")
    stats.update(fps=g["fps"], minimum=g["min_rolling_fps"], renderer=g["renderer"])


def report(dest):
    from road_report import table

    data = {v: measure(dest / v) for v in CONTROLLERS}
    body, tracking = [], []
    for v, (s, _, _) in data.items():
        check_window(dest / v, s, CONTROLLERS[v])
        body.append(
            [
                version_label(v),
                f"{s['distance_m']:.2f}",
                f"{s['rms_mm']:.3f}",
                f"{s['peak_mm']:.3f}",
                f"{s['inside_5']:.1%}",
                f"{s['inside_15']:.1%}",
                f"{s['rtf']:.5f}",
                f"{s['fps']:.2f} / {s['minimum']}",
            ]
        )
        tracking.append(
            [
                version_label(v),
                *(
                    f"{s[k]:.5f}"
                    for k in (
                        "speed_mae",
                        "speed_steady_mae",
                        "yaw_mae",
                        "yaw_steady_mae",
                        "final_speed",
                        "peak_Nm",
                    )
                ),
            ]
        )
    (dest / "summary.json").write_text(json.dumps({v: d[0] for v, d in data.items()}, indent=2) + "\n")
    with (dest / "motion.csv").open("w") as out:
        writer = csv.writer(out)
        writer.writerow(
            [
                "version",
                "t_end_s",
                "x_m",
                "y_m",
                "peak_mm",
                "speed_mps",
                "yaw_radps",
                "target_mps",
                "target_radps",
            ]
        )
        for v, (_, a, r) in data.items():
            for i in range(0, len(a), 50):
                writer.writerow(
                    [v, *a[i + 49, :3], r[i : i + 50].max(), *a[i : i + 50, 54:58].mean(axis=0)]
                )
    plot(data, dest)
    inputs = " · ".join(f"[{version_label(v)} 原始输入]({v}/inputs.csv)" for v in data)
    text = [
        "# 两分钟连续前进、倒车和转向",
        "各版分别用 GPU 驾驶窗口在平地跑 120 s。按键只发送到本次创建的窗口。先前进并向左右各绕一圈，停车后倒车转向，再连续变向，最后倒车转向并停稳。全程没有复位。每版实际进入控制器的 32 次指令变化逐项核对，键盘到达时刻可能有差异。没有连接实体手柄。",
        "![平面轨迹和指令](motion.png)",
        "橙色为 V1，青色为 V2，选择 V2.1 时另画紫色。灰色虚线显示 V2 收到的原始键盘目标。路程按轮轴中点的水平轨迹累计。最低帧率按滑动一秒统计。",
        table(
            ["版本", "路程 m", "RMS mm", "峰值 mm", "≤5 mm", "≤15 mm", "实时倍率", "平均 / 最低 FPS"], body
        ),
        "## 跟踪与停车",
        "这是连续驾驶补测，独立于 16 s 的 M3 评分。键盘目标为突变指令，仿真中的控制器仍限制加速度和加加速度。全程 MAE 包含指令切换。稳态列分别统计速度指令已保持至少 3 s、偏航指令已保持至少 1.5 s 的采样。末秒统计实际车速绝对值的均值。速度单位 m/s，偏航单位 rad/s，力矩单位 N·m。",
        table(["版本", "速度全程", "速度稳态", "偏航全程", "偏航稳态", "末秒车速", "实发峰值"], tracking),
        *[(
            f"{version_label(v)} 采用 {mpc['solved']:,} 次预测结果。等待 {mpc['waiting']} 次，缺测或保护 {mpc['no_measurement']} 次，"
            f"超时 {mpc['timeout']} 次，过期 {mpc['stale']} 次，无效 {mpc['invalid']} 次，无解 {mpc['no_solution']} 次。"
        ) for v, (stats, _, _) in data.items() if (mpc := stats["mpc"])],
        f"[测量摘要](summary.json) · [50 ms 分段数据](motion.csv) · {inputs}",
        "按实际指令与求解时序重新积分，每版 120,000 步。已核对物理回放、遥测、光幕、事件与控制输入。分段数据使用末帧位置，球距取峰值，速度、偏航和原始指令取区间均值。",
    ]
    (dest / "report.md").write_text("\n\n".join(text) + "\n")
    for v, (s, _, _) in data.items():
        print(v, s)
        if not (s["fps"] >= 30 and s["minimum"] >= 30 and abs(s["rtf"] - 1) <= 0.01):
            raise ValueError(f"实时显示未达标 {v}")
        if s["final_speed"] > 0.05 or max(s["speed_steady_mae"], s["yaw_steady_mae"]) > 0.1:
            raise ValueError(f"稳态跟踪或停车超限 {v}")
        if s["rms_mm"] > 30 or s["peak_mm"] > 100:
            raise ValueError(f"球距超限 {v}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--bin", type=Path, default=Path("build/traybot"))
    p.add_argument("--gui", type=Path, default=Path("build-ui/traybot"))
    p.add_argument("--report-only", action="store_true")
    p.add_argument("--hardware", default="d250")
    p.add_argument("--include-mpc21", action="store_true")
    a = p.parse_args()
    if a.include_mpc21:
        CONTROLLERS["v21"] = "mpc21"
    dest = a.out.resolve()
    if Path(__file__).resolve().parents[1] / "run" not in dest.parents:
        p.error("请指定 run/ 之下的目录")
    if not a.report_only:
        if not shutil.which("xdotool"):
            p.error("此项需要 xdotool 和可见的 X11 窗口")
        dest.mkdir(parents=True)
        for version, controller in CONTROLLERS.items():
            drive(a.gui.resolve(), controller, dest / version, hardware=a.hardware)
            verify(a.bin.resolve(), dest / version, dest / (version + "-verify"))
    report(dest)


if __name__ == "__main__":
    main()
