#!/usr/bin/env python3
"""在同一坡道前进、停车后倒回起点。只读实录核对两次经过的轮迹。"""

import argparse
import csv
import json
import shutil
from pathlib import Path

import numpy as np
from drive_endurance import CONTROLLERS, check_window, drive, version_label, measure, verify
from road_repeat import read
from road_report import table
from traces import open_trace

NAMES = {"uphill": "上坡", "downhill": "下坡", "route": "上下坡与颠簸"}
CROSSING = ((2, "w"), (11.2, "W"), (16, "s"), (25.2, "S"))
HILL = ((2, "w"), (6.5, "W"), (11, "w"), (15.7, "W"), (20, "s"), (24.7, "S"), (29, "s"), (33.5, "S"))
PLANS = {"uphill": (39, HILL), "downhill": (39, HILL), "route": (30, CROSSING)}
COLUMNS = ("end_us", "wheel_L_x", "wheel_R_x", "wheel_L_y", "wheel_R_y", "forward", "ball_x", "ball_y")


def crossing(wheels, first, last, backward):
    """首个车轮进入边界到最后一个车轮完全驶出。返回含末帧的切片。"""
    if not backward:
        enter, leave = wheels.max(axis=1) >= first, wheels.min(axis=1) >= last
    else:
        enter, leave = wheels.min(axis=1) <= last, wheels.max(axis=1) <= first
    if not enter.any() or not leave.any() or leave.argmax() <= enter.argmax():
        raise ValueError("轮迹没有完整经过路面")
    return slice(int(enter.argmax()), int(leave.argmax()) + 1)


def inspect(folder, kind):
    seconds, commands = PLANS[kind]
    stats, a, radius = measure(folder, seconds=seconds, commands=commands)
    info = read(folder / "metrics.json")
    road = info["road"]
    if road["kind"] != kind or road["off_map"] or not road["covered"]:
        raise ValueError(f"路段或轮迹异常 {folder}")
    if (road["grade_deg"], road["start_m"], road["length_m"], road["amplitude_m"]) != (8, 2.4, 6, 0.01):
        raise ValueError("路面配置异常")
    wheel = read(folder / "manifest.json")["config"]["wheel_radius"]
    with open_trace(folder / "telemetry.csv") as stream:
        names = stream.readline().decode().strip().split(",")
        d = np.loadtxt(stream, delimiter=",", usecols=[names.index(x) for x in COLUMNS])
    if not (
        np.allclose(d[:, 0], a[:, 0] * 1e6, rtol=0, atol=1e-5)
        and np.allclose(d[:, 5], a[:, 54], rtol=0, atol=1e-8)
        and np.allclose(np.hypot(d[:, 6], d[:, 7]) * 1000, radius, rtol=0, atol=1e-6)
    ):
        raise ValueError("回放与遥测不符")
    split = int(np.flatnonzero(a[:, 56] < 0)[0])
    legs = []
    for start, stop in ((0, split), (split, len(a))):
        back = bool(start)
        xy = d[start:stop, 1:5]
        part = crossing(xy[:, :2], road["start_m"] - wheel, road["end_m"] + wheel, back)
        x = xy[part]
        seg = slice(start + part.start, start + part.stop)
        r = radius[seg]
        leg = {
            "enter_s": float(a[seg.start, 0]),
            "leave_s": float(a[seg.stop - 1, 0]),
            "rms_mm": float(np.sqrt(np.mean(r**2))),
            "peak_mm": float(np.max(r)),
            "inside15": float(np.mean(r <= 15)),
            "mean_speed_mps": float(np.mean(a[seg, 54])),
        }
        if kind == "route":
            # 两个坑属于世界坐标下的同一边车轮。倒车时先遇右坑，后遇左坑。
            for i, name in enumerate(("left", "right")):
                cx = road["start_m"] + (0.38 + 0.2 * i) * road["length_m"] + 0.14
                cy = (0.5 - i) * road["track"]
                leg[name + "_mm"] = float(np.hypot(x[:, i] - cx, x[:, 2 + i] - cy).min() * 1000)
        legs.append(leg)
    rest = []
    for idx in np.r_[np.flatnonzero((a[1:, 56] != 0) & (a[:-1, 56] == 0)) + 1, len(a)][1:]:
        samples = a[idx - 1000 : idx]
        if len(samples) != 1000 or np.any(samples[:, 56] != 0):
            raise ValueError("未获得足够停车记录")
        row = {
            "end_s": float(samples[-1, 0]),
            "x_m": float(samples[:, 1].mean()),
            "mean_abs_speed_mps": float(np.mean(np.abs(samples[:, 54]))),
            "drift_mm": float(np.ptp(samples[:, 1]) * 1000),
        }
        if kind != "route" and len(rest) in (0, 2):
            pos = d[idx - 1000 : idx, 1:3]
            if pos.min() < road["start_m"] + 0.6 or pos.max() > road["end_m"] - 0.6:
                raise ValueError("坡中停车未落在恒坡段")
        rest.append(row)
    stats.update(
        outbound=legs[0],
        inbound=legs[1],
        stops=rest,
        final_x_m=float(a[-1, 1]),
        final_y_m=float(a[-1, 2]),
        peak_y_m=float(np.abs(a[:, 2]).max()),
    )
    return stats, a, radius


def plot(data, dest):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties

    font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if font.exists():
        plt.rcParams["font.family"] = FontProperties(fname=font).get_name()
    fig, axes = plt.subplots(3, 2, figsize=(12, 8), constrained_layout=True)
    for (kind, name), row in zip(NAMES.items(), axes, strict=True):
        for v, color in zip(CONTROLLERS, ("#b7530c", "#007b77", "#8044ac")):
            stats, a, r = data[kind, v]
            row[0].plot(a[:, 0], a[:, 1], color=color, lw=1.5, label=version_label(v))
            row[1].plot(a[:, 0], r, color=color, lw=1.2, label=version_label(v))
            if v == "v2":
                for ax in row:
                    for key in ("outbound", "inbound"):
                        segment = stats[key]
                        ax.axvspan(segment["enter_s"], segment["leave_s"], color="#e1edf2", zorder=-2)
        row[0].set_title(name + "　轮轴中点 X / m", loc="left")
        row[1].set_title("小球到盘心距离 / mm", loc="left")
        row[0].set_ylim(-1, 12)
        row[1].set_ylim(0, max(35, 1.1 * max(data[kind, v][2].max() for v in CONTROLLERS)))
        for ax in row:
            ax.set_xlim(0, PLANS[kind][0])
            ax.grid(alpha=0.22)
            ax.spines[["top", "right"]].set_visible(False)
    for ax in axes[-1]:
        ax.set_xlabel("仿真时间 / s")
    axes[0, 0].legend(loc="upper left", ncols=2)
    fig.savefig(dest / "travel.png", dpi=145)
    plt.close(fig)


def report(dest):
    results, data, records, passes, stops = {}, {}, [], [], []
    with (dest / "travel.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            ["road", "version", "time_s", "x_m", "y_m", "speed_mps", "requested_mps", "ball_peak_mm"]
        )
        for kind, title in NAMES.items():
            results[kind] = {}
            for v, controller in CONTROLLERS.items():
                folder = dest / kind / v
                stats, a, radius = data[kind, v] = inspect(folder, kind)
                check_window(folder, stats, controller)
                results[kind][v] = stats
                for i in range(0, len(a), 50):
                    j = i + 49
                    w.writerow([kind, v, *a[j, :3], a[j, 54], a[j, 56], radius[i : j + 1].max()])
                records.append(
                    [
                        title,
                        version_label(v),
                        f"{stats['rms_mm']:.3f}",
                        f"{stats['peak_mm']:.3f}",
                        f"{stats['inside_15']:.2%}",
                        f"{stats['final_x_m'] * 1000:+.1f} / {stats['final_y_m'] * 1000:+.1f}",
                        f"{stats['rtf']:.5f}",
                        f"{stats['fps']:.2f} / {stats['minimum']}",
                    ]
                )
                for name, key in (("前进", "outbound"), ("倒车", "inbound")):
                    leg = stats[key]
                    offset = f"{leg['left_mm']:.1f} / {leg['right_mm']:.1f}" if kind == "route" else "—"
                    passes.append(
                        [
                            title,
                            version_label(v),
                            name,
                            f"{leg['enter_s']:.2f}～{leg['leave_s']:.2f}",
                            f"{leg['rms_mm']:.2f}",
                            f"{leg['peak_mm']:.2f}",
                            f"{leg['inside15']:.1%}",
                            f"{leg['mean_speed_mps']:+.3f}",
                            offset,
                        ]
                    )
                if kind != "route":
                    for idx, label in ((0, "前进"), (2, "倒车")):
                        s = stats["stops"][idx]
                        stops.append(
                            [
                                title,
                                version_label(v),
                                label,
                                f"{s['x_m']:.3f}",
                                f"{s['mean_abs_speed_mps']:.5f}",
                                f"{s['drift_mm']:.2f}",
                            ]
                        )
    plot(data, dest)
    (dest / "summary.json").write_text(json.dumps(results, indent=2) + "\n")
    lines = [
        "# 坡中停车、再起步与原路倒回",
        "各控制器均使用 GPU 驾驶窗口。按预定时刻发出前进、松开和倒车按键，实际指令到达时间随显示节拍稍有差异。正向速度目标 1.2 m/s，倒车 −1.2 m/s。每一局从原点出发，驶过整段路面，停车后原路倒回。全程不调头、不复位、不按轮迹或球位调整输入。",
        "上坡和下坡各为 8°，长 6 m。去程和返程都在恒坡段停车再起步，单局 39 s。连续路线为相同长度的 8° 上下坡，叠加 10 mm 凸台、横槽、左右轮凹坑与两周期起伏，单局 30 s，坡中不停。各局都用实际输入重新积分。",
        "![往返轨迹与球距](travel.png)",
        "浅蓝底色为 V2 的两次过障时段。左图两条曲线大部分重叠。球距取整局所有仿真步，终点偏差取相对原点的有符号坐标。最低帧率按滑动一秒统计。",
        table(
            ["路面", "版本", "RMS mm", "峰值 mm", "≤15 mm", "终点 X / Y mm", "实时倍率", "平均 / 最低 FPS"],
            records,
        ),
        "## 去程和返程",
        "按实测轮迹从任一轮进入到双轮完全驶出计算，路段两端各计入一个轮半径。此处不含出段后的恢复时间。正向车速为正，负值代表倒车。恒坡段含停车过程。坑心偏差是指定轮心与坑中心在水平面内的最短距离，每次穿越单独计算。倒车时先过右坑。",
        table(
            [
                "路面",
                "版本",
                "方向",
                "时段 s",
                "RMS mm",
                "峰值 mm",
                "≤15 mm",
                "平均车速 m/s",
                "左 / 右坑心偏差 mm",
            ],
            passes,
        ),
        "## 坡上停稳情况",
        "按再次起步指令到达前完整一秒统计。坡上停车时两轮均须位于恒坡区域。位置波动为一秒内 X 坐标的最大值减去最小值。",
        table(["路面", "版本", "行驶方向", "平均位置 X m", "平均绝对车速 m/s", "位置波动 mm"], stops),
        "这六局是驾驶模式补测，单独核对完整往返、停车情况和球位，未并入 16 s 脚本的通过数。[逐局摘要](summary.json) · [每 50 ms 一行的轨迹与球距峰值](travel.csv)",
    ]
    (dest / "report.md").write_text("\n\n".join(lines) + "\n")
    for (kind, v), (s, _, _) in data.items():
        print(
            kind,
            v,
            round(s["rms_mm"], 3),
            round(s["peak_mm"], 3),
            round(s["rtf"], 6),
            round(s["fps"], 2),
            s["minimum"],
        )
        if not (s["fps"] >= 30 and s["minimum"] >= 30 and abs(s["rtf"] - 1) <= 0.01):
            raise ValueError(f"实时显示未达标 {kind} {v}")
        if any(
            leg.get(k, 0) > 100 for leg in (s["outbound"], s["inbound"]) for k in ("left_mm", "right_mm")
        ):
            raise ValueError(f"轮迹未对准指定坑位 {kind} {v}")
        if any(stop["mean_abs_speed_mps"] > 0.05 for stop in s["stops"]):
            raise ValueError(f"停车后末秒速度超限 {kind} {v}")
        if s["rms_mm"] > 30 or s["peak_mm"] > 100:
            raise ValueError(f"球距超限 {kind} {v}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--bin", type=Path, default=Path("build/traybot"))
    parser.add_argument("--gui", type=Path, default=Path("build-ui/traybot"))
    parser.add_argument("--report-only", action="store_true")
    parser.add_argument("--hardware", default="d250")
    parser.add_argument("--include-mpc21", action="store_true")
    a = parser.parse_args()
    if a.include_mpc21:
        CONTROLLERS["v21"] = "mpc21"
    dest = a.out.resolve()
    if Path(__file__).resolve().parents[1] / "run" not in dest.parents:
        parser.error("请指定 run/ 之下的目录")
    if not a.report_only:
        if not shutil.which("xdotool"):
            parser.error("需要 xdotool 和可见的 X11 窗口")
        dest.mkdir(parents=True)
        for kind, (seconds, keys) in PLANS.items():
            road = dest / kind
            road.mkdir()
            opts = ("--terrain", kind, "--grade-deg", "8", "--length-m", "6", "--relief-mm", "10")
            for v, controller in CONTROLLERS.items():
                drive(a.gui.resolve(), controller, road / v, seconds=seconds, keys=keys, options=opts, hardware=a.hardware)
                verify(a.bin.resolve(), road / v, road / (v + "-verify"))
    report(dest)


if __name__ == "__main__":
    main()
