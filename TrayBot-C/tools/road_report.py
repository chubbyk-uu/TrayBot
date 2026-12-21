#!/usr/bin/env python3
"""读取同批原生路测的实录，复核指标，生成可离线查看的成对报告。"""

import argparse
import base64
import csv
import hashlib
import json
import shlex
from collections import Counter, defaultdict
from pathlib import Path
from statistics import mean

import numpy as np
from roads import EXPLORATORY, SLOPES, SUITES, VERSIONS

NAMES = {
    "flat": "平地",
    "uphill": "上坡",
    "downhill": "下坡",
    "wave": "起伏路",
    "step": "凸台",
    "groove": "凹槽",
    "pit": "凹坑",
    "rough": "连续颠簸",
    "route": "坡道连续颠簸",
}
SIDES = {"left": "左轮", "right": "右轮", "both": "双轮"}
GROUPS = {
    "smoke": "快速检查",
    "nominal": "常规路况",
    "combined": "复合动作",
    "geometry": "高度与立柱",
    "sharp": "直角凸台与凹槽",
    "disturbed": "初态和传感扰动",
    "resolution": "步长与网格",
    "limits": "极限扫描",
    "routes": "坡道连续颠簸",
    "maneuvers": "制动与 S 弯",
    "impulses": "冲量",
    "uncertainty": "未知载荷与摩擦",
    "holdout": "留出种子",
    "approach": "单轮越障速度扫描",
    "phase": "左轮凸台位置对照",
    "transfer": "新尺寸与速度复验",
}
REASONS = {
    "fallen": "车体触地",
    "tilt": "倾角超限",
    "lost": "落球",
    "rim": "碰框",
    "missed": "未完整通过",
    "ball_peak_mm": "球位峰值",
    "ball_rms_mm": "球位 RMS",
    "speed_mae": "速度跟踪",
    "yaw_mae": "偏航跟踪",
    "stop_mae": "停车误差",
}
VERS = list(VERSIONS)
COMPARISON = ("nominal", "combined", "geometry", "disturbed", "resolution")
# TBV1REP1 对应 include/tb/eval.hpp 的 Snapshot，71 个连续的 double。
FRAME_DOUBLES = 71
MOTOR = slice(35, 39)
BALL = slice(43, 45)
PERIOD_MS = 40


def parse(value):
    if value == "":
        return None
    if value in ("True", "False"):
        return value == "True"
    try:
        return float(value)
    except ValueError:
        return value


def require(ok, note):
    if not ok:
        raise ValueError(note)


def read_rows(root):
    with (root / "summary.csv").open() as f:
        rows = [{k: parse(v) for k, v in r.items()} for r in csv.DictReader(f)]
    plan = json.loads((root / "plan.json").read_text())
    require(len(rows) == len(plan) and rows and len(rows) % 2 == 0, "计划与实测记录数量不符")
    for (suite, case, version, args), row in zip(plan, rows):
        require(
            [suite, case, version, args]
            == [row["suite"], row["case"], row["version"], shlex.split(row["cmd"])],
            "计划与记录不一致",
        )
        row["dir"] = root / suite / version / case
        row["stabilization"] = (
            args[args.index("--stabilization") + 1] if "--stabilization" in args else "standard"
        )
    require(len({r["stabilization"] for r in rows}) == 1, "一个批次内的抗扰策略不一致")
    for suite in {r["suite"] for r in rows}:
        expected = [c.key for c in SUITES[suite]()]
        for version in VERS:
            require(
                expected == [r["case"] for r in rows if r["suite"] == suite and r["version"] == version],
                f"工况遗漏或顺序不同 {suite}/{version}",
            )
    return rows


def crossing_stats(r, radial, dt):
    """从步末记录复算过障区间。首尾两帧均计入，提前终止时保留已走过的区间。"""
    entry, clear = r["entry_s"], r["clear_s"]
    if entry is None:
        require(
            clear is None and r["local_ball_rms_mm"] is None and r["local_ball_peak_mm"] is None,
            r["dir"],
        )
        return
    for t in (entry, clear):
        if t is not None:
            tick = round(t / dt)
            require(1 <= tick <= len(radial) and abs(tick * dt - t) < 1e-9, r["dir"])
    require(clear is None or clear >= entry, r["dir"])
    first = round(entry / dt) - 1
    end = len(radial) if clear is None else round((clear + 0.5) / dt)
    require(0 <= first < min(end, len(radial)), r["dir"])
    crossing = radial[first:end]
    require(
        abs(np.sqrt(np.mean(crossing**2)) - r["local_ball_rms_mm"]) < 1e-7
        and abs(crossing.max() - r["local_ball_peak_mm"]) < 1e-7,
        f"过障段球距不符 {r['dir']}",
    )
    for mm in (5, 10, 15, 30):
        r[f"local_inside_{mm}_fraction"] = float(np.mean(crossing <= mm))


def frames(r):
    """一局一读。即使是提前结束的失败局，也核对到最后一个采样点。"""
    path = r["dir"] / "replay.bin"
    require(hashlib.sha256((r["dir"] / "model.xml").read_bytes()).hexdigest() == r["model_sha256"], path)
    data = path.read_bytes()
    require(data[:8] == b"TBV1REP1" and hashlib.sha256(data).hexdigest() == r["replay_sha256"], path)
    a = np.frombuffer(data, "=f8", offset=8).reshape(-1, FRAME_DOUBLES)
    dt = a[0, 0]
    require(
        dt in (0.001, 0.0005)
        and abs(a[-1, 0] - r["duration_s"]) < 1e-9
        and np.max(abs(np.diff(a[:, 0]) - dt), initial=0) < 1e-9,
        path,
    )
    radial = np.hypot(a[:, BALL.start], a[:, BALL.start + 1]) * 1000
    t = a[:, MOTOR]
    require(
        abs(radial.max() - r["ball_peak_mm"]) < 1e-7
        and abs(np.sqrt(np.mean(radial**2)) - r["ball_rms_mm"]) < 1e-7
        and np.max(np.abs(t)) <= 4.0000001,
        path,
    )
    require(
        max(abs(abs(t[:, i]).max() - r[f"peak_{motor}_Nm"]) for i, motor in enumerate("LRPT")) < 1e-7, path
    )
    # 限幅按执行器的 1 ms 时钟更新。半步的后 0.5 ms 保持前一拍下发值。
    stride = round(0.001 / dt)
    limits = a[::stride, 39:43]
    require(np.all(np.abs(t[::stride]) <= limits + 1e-9), f"力矩超过执行时可用量 {path}")
    if stride == 2:
        require(np.array_equal(t[1::2], t[0 : len(t) - 1 : 2]), f"半步保持错误 {path}")
    rms = np.sqrt(np.mean(t * t, axis=0))
    require(max(abs(rms[i] - r[f"rms_{motor}_Nm"]) for i, motor in enumerate("LRPT")) < 1e-7, path)
    # Snapshot 是区间末状态。车速、偏航、停车窗口按区间起点取上一帧，左闭右开。
    ok = r["end"] == "time" and r["covered"] and abs(r["duration_s"] - 16) < 1e-9
    ok = ok and radial.max() <= 100 and np.mean(radial**2) <= 30**2
    for field, col, start, end, goal, bound in (
        ("speed_mae", 54, 4.5, 5.8, r["target_mps"], 0.1),
        ("yaw_mae", 55, 7.0, 8.5, r["yaw_target"], 0.1),
        ("stop_mae", 54, 15.0, 16.0, 0.0, 0.05),
    ):
        signal = a[round(start / dt) - 1 : min(round(end / dt), len(a)) - 1, col]
        if signal.size:
            error = np.mean(np.abs(signal - goal))
            require(r[field] is not None and abs(error - r[field]) < 1e-9, f"{field} {path}")
            ok = ok and error <= bound
        else:
            require(r[field] is None, f"{field} 无采样却有结果 {path}")
            ok = False
    require(ok == r["pass"], f"复算判定不同 {path}")
    for mm in (5, 10, 15, 30):
        key = f"inside_{mm}_fraction"
        fraction = float(np.mean(radial <= mm))
        if key in r:
            require(abs(r[key] - fraction) < 1e-9, f"{key} {path}")
        r[key] = fraction
    crossing_stats(r, radial, dt)
    return a, radial


def pack(a, radius):
    """浏览器用 40 ms 区间。保留球距和力矩峰值，其余曲线用区间均值。"""
    size = round(0.001 * PERIOD_MS / a[0, 0])
    index = np.arange(0, len(a), size)
    lengths = np.diff(np.append(index, len(a)))
    avg = np.add.reduceat(a[:, 54:58], index, axis=0) / lengths[:, None]
    signals = np.column_stack(
        (
            np.maximum.reduceat(radius, index) * 100,
            avg * 1000,
            np.maximum.reduceat(np.max(abs(a[:, MOTOR]), axis=1), index) * 1000,
        )
    )
    binary = np.clip(np.round(signals), -32767, 32767).astype("<i2")
    return base64.b64encode(binary).decode()


def present(r):
    c = r["cmd"]
    args = shlex.split(c)
    args[0] = "./build/traybot"
    del args[args.index("--out") :]
    # The archived V1/V2 road plans predate chassis and sensor selection.
    if "--hardware" not in args:
        args.extend(["--hardware", "base"])
    if "--legacy-sensors" not in args:
        args.append("--legacy-sensors")
    return shlex.join(args)


def csv_file(path, rows):
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)


def compare(rows, dest):
    pairs = []
    browser = []
    count = 0
    fields = (
        "pass",
        "issues",
        "end",
        "duration_s",
        "ball_rms_mm",
        "ball_peak_mm",
        "speed_mae",
        "yaw_mae",
        "stop_mae",
        "max_tilt_deg",
        "peak_Nm",
        "saturation_fraction",
        "local_speed_mae",
        "local_speed_min",
        "local_speed_max",
        "local_ball_rms_mm",
        "local_ball_peak_mm",
        "local_inside_5_fraction",
        "local_inside_10_fraction",
        "local_inside_15_fraction",
        "local_inside_30_fraction",
        "wheel_unload_ms",
        "ball_flight_ms",
        "recovery_15_s",
        "inside_15_fraction",
        "inside_30_fraction",
        "last_second_ball_rms_mm",
        "positive_J",
        "entry_s",
        "clear_s",
        "peak_ball_s",
        "ground_geom",
        "brake_distance_m",
        "brake_time_s",
        "push_recovery_s",
        "reverse_yaw_mae",
        "fallback",
        "mpc_timeout",
        "first_violation_s",
        "first_violation",
        "inside_5_fraction",
        "inside_10_fraction",
    )
    for l, r in zip(rows[::2], rows[1::2]):
        require(
            l["version"] == "v1"
            and r["version"] == "v2"
            and all(
                l[k] == r[k]
                for k in ("suite", "case", "model_sha256", "seed", "delay_us", "yaw_target", "target_mps")
            ),
            r["case"],
        )
        m, n = [json.loads((v["dir"] / "manifest.json").read_text()) for v in (l, r)]
        require(
            all(
                m[k] == n[k] for k in ("config", "boxes", "initial", "library_sha256", "executable_sha256")
            ),
            "初始状态、模型配置或运行库不匹配 " + r["case"],
        )
        require(
            m["trial"].pop("controller") == "classical"
            and n["trial"].pop("controller") == "mpc"
            and m["trial"].get("stabilization", "standard") == l["stabilization"]
            and m["trial"] == n["trial"],
            "除控制器外的条件有差异 " + r["case"],
        )
        a, b = frames(l), frames(r)
        require(a[0][0, 0] == b[0][0, 0], "不同积分周期不能做逐帧配对")
        n = min(len(a[0]), len(b[0]))
        require(np.array_equal(a[0][:n, 56:58], b[0][:n, 56:58]), "下发指令不一致 " + r["case"])
        row = {"suite": l["suite"], "case": l["case"], "common_s": a[0][n - 1, 0]}
        pair = {
            k: l[k]
            for k in ("suite", "case", "kind", "target_mps", "side", "length_m", "grade_deg", "amplitude_m")
        }
        pair["box"] = l.get("surface") == "box" or l["suite"] == "sharp"
        for v, data, (state, radius) in (("v1", l, a), ("v2", r, b)):
            count += len(state)
            row[v + "_pass"] = data["pass"]
            row[v + "_rms_mm"] = np.sqrt(np.mean(radius[:n] ** 2))
            row[v + "_peak_mm"] = radius[:n].max()
            row[v + "_speed_mae"] = np.mean(abs(state[:n, 54] - state[:n, 56]))
            row[v + "_yaw_mae"] = np.mean(abs(state[:n, 55] - state[:n, 57]))
            row[v + "_peak_Nm"] = np.max(abs(state[:n, MOTOR]))
            row[v + "_rms_Nm"] = np.sqrt(np.mean(state[:n, MOTOR] ** 2))
            for mm in (5, 10, 15, 30):
                row[f"{v}_common_inside_{mm}_fraction"] = np.mean(radius[:n] <= mm)
                row[f"{v}_local_inside_{mm}_fraction"] = data.get(f"local_inside_{mm}_fraction")
            content = {k: data.get(k) for k in fields}
            content.update(cmd=present(data), trace=pack(state, radius), common_rms=row[v + "_rms_mm"])
            pair[v] = content
        pair["common_s"] = row["common_s"]
        browser.append(pair)
        pairs.append(row)
    csv_file(dest / "common.csv", pairs)
    receipt = {
        "pairs": len(pairs),
        "runs": len(rows),
        "samples": count,
        "sha256_checked": len(rows),
        "period_ms": PERIOD_MS,
        "schema": "TBV1REP1",
        "models_match": True,
        "commands_match": True,
        "initial_conditions_match": True,
        "trial_options_match": True,
        "model_files_checked": len(rows),
        "actuator_envelope_checked": True,
        "actuator_hold_checked": True,
        "tracking_windows_checked": True,
        "scores_checked": len(rows),
    }
    (dest / "verification.json").write_text(json.dumps(receipt, indent=2) + "\n")
    page = Path(__file__).with_name("road_dashboard.html").read_text()
    payload = json.dumps(
        {
            "names": NAMES,
            "sides": SIDES,
            "suites": GROUPS,
            "errors": REASONS,
            "stabilization": rows[0]["stabilization"],
            "pairs": browser,
            "period_ms": PERIOD_MS,
        },
        ensure_ascii=False,
        allow_nan=False,
        separators=(",", ":"),
    )
    (dest / "index.html").write_text(page.replace("/*DATA*/", payload.replace("<", "\\u003c")))
    return pairs, receipt


def section(rows, **fields):
    return [r for r in rows if all(r[k] == v for k, v in fields.items())]


def fmt(v, precision=2):
    return f"{v:.{precision}f}" if v is not None else "—"


def table(titles, body):
    return "\n".join(
        "| " + " | ".join(map(str, line)) + " |" for line in [titles, ["---"] * len(titles), *body]
    )


def cases(rows):
    return f"{sum(r['pass'] for r in rows)}/{len(rows)}"


def label(r):
    k = r["kind"]
    h = r["grade_deg"] if k in SLOPES else r["amplitude_m"] * 1000
    unit = "°" if k in SLOPES else " mm"
    desc = NAMES[k]
    if k == "route":
        desc += f" {r['grade_deg']:g}°"
    if k != "flat":
        desc += f" {h:g}{unit}"
    if k in ("groove", "pit", "wave"):
        desc += f" × {r['length_m']:g} m"
    if r["side"] != "both":
        desc += " " + SIDES[r["side"]]
    return desc


def limit_groups(rows):
    # Each element corresponds to one measured point, even after an earlier failure.
    groups = defaultdict(dict)
    for r in rows:
        k = r["kind"]
        if k == "flat":
            continue
        title = NAMES[k]
        if k in ("wave", "groove", "pit"):
            title += f" {r['length_m']:g} m"
        if k in ("groove", "step", "pit"):
            title += " " + SIDES[r["side"]]
        h = round(r["grade_deg"] if k in SLOPES else r["amplitude_m"] * 1000)
        group = groups[title].setdefault(h, {})
        group[r["version"]] = r
    return {name: sorted(levels.items()) for name, levels in groups.items()}


def limits_plot(plt, rows, dest):
    from matplotlib.patches import Rectangle

    colors = {
        (True, True): "#08796f",
        (False, False): "#e8c3b9",
        (True, False): "#ea9b41",
        (False, True): "#6a8ab9",
    }
    labels = ["两版通过", "两版失败", "仅 V1 通过", "仅 V2 通过"]
    fig, axes = plt.subplots(2, 2, figsize=(18, 14))
    fig.subplots_adjust(left=0.09, right=0.99, top=0.891, bottom=0.044, hspace=0.18, wspace=0.23)
    for speed, ax in zip((0.6, 1.2, 2, 3), axes.flat):
        groups = limit_groups(section(rows, target_mps=speed))
        ax.set_xlim(0, 15)
        ax.set_ylim(len(groups), 0)
        ax.set_title(f"{speed:g} m/s", loc="left", fontsize=15, pad=8)
        ax.set_xticks([])
        ax.set_yticks(np.arange(len(groups)) + 0.5, list(groups), fontsize=10)
        ax.tick_params(length=0)
        for i, items in enumerate(groups.values()):
            for k, (mag, samples) in enumerate(items):
                status = tuple(samples[v]["pass"] for v in VERS)
                ax.add_patch(Rectangle((k, i), 0.94, 0.92, facecolor=colors[status], edgecolor="none"))
                ax.text(
                    k + 0.47,
                    i + 0.45,
                    str(mag),
                    ha="center",
                    va="center",
                    fontsize=9,
                    color="white" if status[1] else "#472a21",
                )
        for spine in ax.spines.values():
            spine.set_visible(False)
    fig.text(0.024, 0.959, "离散极限测试   /   各格为实际测试的角度或高度", size=21, color="#153346")
    fig.text(
        0.024,
        0.931,
        "坡度单位 °，其他幅值单位 mm。凹槽和凹坑所标长度沿行进方向，起伏路长度为波长。空白处未设测试点。",
        size=12,
    )
    fig.legend(
        [Rectangle((0, 0), 1, 1, color=c) for c in colors.values()],
        labels,
        ncol=4,
        loc="upper right",
        bbox_to_anchor=(0.995, 0.989),
        frameon=False,
        fontsize=11,
    )
    fig.savefig(dest / "limits.png", dpi=145)
    plt.close(fig)


def approach_matrix(rows):
    speeds = sorted({r["target_mps"] for r in rows})
    matrix = []
    for kind, surface, name in (
        ("step", "hfield", "凸台 10 mm · 过渡边"),
        ("step", "box", "凸台 10 mm · 直角边"),
        ("groove", "hfield", "宽槽 10 mm · 过渡边"),
        ("groove", "box", "宽槽 10 mm · 直角边"),
        ("pit", "hfield", "凹坑 20 mm · 圆滑边"),
    ):
        for version in VERS:
            trials = section(rows, kind=kind, surface=surface, version=version)
            cells = [section(trials, target_mps=v) for v in speeds]
            require(all(len(s) == 12 for s in cells), "单轮速度扫描缺少复验")
            matrix.append((name + "   " + version.upper(), cells))
    return speeds, matrix


def approach_plot(plt, trials, dest):
    from matplotlib.colors import LinearSegmentedColormap

    speeds, rows = approach_matrix(trials)
    counts = np.array([[sum(r["pass"] for r in group) for group in cells] for _, cells in rows])
    colors = LinearSegmentedColormap.from_list(
        "score", ["#923a34", "#efba8e", "#f5f2da", "#89c9be", "#08665d"]
    )
    fig, ax = plt.subplots(figsize=(12, 6.7))
    fig.subplots_adjust(top=0.78, bottom=0.105, left=0.215, right=0.975)
    fig.text(0.025, 0.92, "单轮越障   /   每格 12 局的通过数", color="#123945", fontsize=18, weight="bold")
    fig.text(
        0.025,
        0.865,
        "目标车速  m/s     ·     左右轮  ×  3 组入射条件  ×  1 与 0.5 ms 物理步长",
        fontsize=11,
    )
    ax.imshow(counts, aspect="auto", vmin=0, vmax=12, cmap=colors, interpolation="nearest")
    ax.set_xticks(range(len(speeds)), [f"{v:.1f}" for v in speeds])
    ax.set_yticks(range(len(rows)), [name for name, _ in rows])
    ax.tick_params(length=0, pad=8)
    ax.xaxis.tick_top()
    for edge in ax.spines.values():
        edge.set_visible(False)
    for y in range(1, len(rows), 2):
        ax.axhline(y + 0.5, color="white", lw=4)
    for (y, x), n in np.ndenumerate(counts):
        ax.text(
            x,
            y,
            str(n),
            ha="center",
            va="center",
            weight="bold",
            fontsize=11,
            color="#fff" if n < 2 or n > 10 else "#253443",
        )
    fig.text(
        0.025,
        0.041,
        "凸台与凹坑沿行驶方向均长 240 mm，槽宽 220 mm。不同车速的判定可能不单调。",
        fontsize=10,
    )
    fig.savefig(dest / "approach.png", dpi=155)
    plt.close(fig)


def plots(rows, dest, baseline=None):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties

    cjk = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if cjk.exists():
        plt.rcParams["font.family"] = FontProperties(fname=str(cjk)).get_name()
    plt.rcParams.update(
        {
            "axes.unicode_minus": False,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.edgecolor": "#bfd1d5",
            "axes.titlelocation": "left",
            "axes.labelcolor": "#335364",
            "axes.titlecolor": "#143747",
            "legend.frameon": False,
            "lines.linewidth": 1.4,
            "text.color": "#334d5c",
            "xtick.color": "#486271",
            "ytick.color": "#486271",
        }
    )
    colors = ("#bc621e", "#007f7b")
    limits = section(rows, suite="limits")
    if limits:
        limits_plot(plt, limits, dest)
    approach = section(rows, suite="approach")
    if approach:
        approach_plot(plt, approach, dest)
    samples = [
        ("nominal", c)
        for c in (
            "uphill-12-both-v1.2",
            "downhill-12-both-v1.2",
            "wave-30-both-v1.2",
            "step-10-left-v1.2",
            "groove-10-both-v1.2",
            "pit-20-right-v1.2",
            "rough-10-both-v1.2-l6",
        )
    ] + [("routes", "route-10-both-v1.2-l6-g8")]
    show = [section(rows, suite=s, case=c) for s, c in samples]
    show = [pair for pair in show if pair]
    if show:
        fig, axes = plt.subplots(
            (len(show) + 1) // 2,
            2,
            figsize=(14, 2.6 * ((len(show) + 1) // 2)),
            squeeze=False,
            layout="constrained",
        )
        for ax, pair in zip(axes.flat, show):
            l = pair[0]
            if l["entry_s"] is not None and l["clear_s"] is not None:
                ax.axvspan(l["entry_s"], l["clear_s"], color="#e6f1f3", zorder=-1)
            for r, color in zip(pair, colors):
                a, radius = frames(r)
                ax.plot(
                    a[:, 0],
                    radius,
                    color=color,
                    label=r["version"].upper() + "   " + fmt(radius.max(), 1) + " mm",
                )
            ax.set_title(label(l), size=12)
            ax.axhline(15, color="#718c93", lw=1, ls="--", alpha=0.8)
            ax.set_xlim(0, 16)
            ax.set_ylim(0, max(25, max(r["ball_peak_mm"] for r in pair) * 1.15))
            ax.grid(axis="y", alpha=0.14)
            ax.legend(loc="upper left", fontsize=9)
            ax.set_ylabel("球距 / mm")
        for ax in list(axes.flat)[len(show) :]:
            ax.set_axis_off()
        for ax in axes[-1]:
            ax.set_xlabel("仿真时间 / s")
        fig.suptitle(
            "1.2 m/s   ·   球到托盘中心的距离     /     图例标注单局峰值，虚线为 15 mm", fontsize=16
        )
        fig.savefig(dest / "curves.png", dpi=145)
        plt.close(fig)
    if not baseline:
        return
    compare_data = []
    for s, c in (
        ("nominal", "step-10-left-v1.2"),
        ("nominal", "groove-10-both-v1.2"),
        ("nominal", "uphill-12-both-v1.2"),
        ("maneuvers", "flat-0-both-v3-slalom-l"),
    ):
        before, after = [section(data, suite=s, case=c) for data in (baseline, rows)]
        if not before or not after:
            continue
        for u, v in zip(before, after):
            require(u["model_sha256"] == v["model_sha256"], "消融对照物理模型改变")
            compare_data.append((u, v))
    if compare_data:
        fig, axes = plt.subplots(
            len(compare_data) // 2,
            2,
            squeeze=False,
            figsize=(14, 2.7 * (len(compare_data) // 2)),
            layout="constrained",
        )
        for ax, (u, v) in zip(axes.flat, compare_data):
            for j, r in enumerate((u, v)):
                a, radius = frames(r)
                tag = (
                    ["原版", "改进版"][j]
                    + "   "
                    + fmt(radius.max(), 1)
                    + " mm   "
                    + ("通过" if r["pass"] else "失败")
                )
                color = ["#ac6753", "#087a76"][j]
                ax.plot(a[:, 0], radius, color=color, label=tag)
                if r["end"] != "time":
                    ax.scatter(a[-1, 0], radius[-1], marker="x", color=color)
            ax.set_title(
                v["version"].upper() + "   " + ("3 m/s 换向" if v["suite"] == "maneuvers" else label(v))
            )
            ax.legend(fontsize=9, loc="upper left")
            ax.set_ylabel("球距 / mm")
            ax.set_xlim(0, 16)
            ax.grid(axis="y", alpha=0.14)
        fig.suptitle("同模型、同指令   /   碰框或倒地的曲线止于首个终止帧", fontsize=16)
        fig.savefig(dest / "before_after.png", dpi=140)
        plt.close(fig)


def write_limits(rows, dest):
    out = [
        "# 逐挡极限记录",
        "每格按左侧给出的幅值从小到大排列，所有预设点均运行。✓ 通过，地为车体触地，框为碰框，倒为倾角超过 35°，落为球掉出，偏为未通过目标路段，球为球位超限，速为车速超限，向为偏航超限，停为停车超限。若有多个问题，此处只显示首项，完整原因在 [指标表](summary.csv) 的 issues 列。",
        "坡面角单位为度，其他幅值单位为毫米。通过点可能不连续。窄槽两侧可同时承载轮胎，即使进一步加深，轮心也不一定掉得更深。凹坑测试的名义深度为剖面中心值，横向离散和轮宽会影响实际接触。",
        "![逐点极限图](limits.png)",
    ]
    code = {
        "fallen": "地",
        "rim": "框",
        "tilt": "倒",
        "lost": "落",
        "missed": "偏",
        "ball_peak_mm": "球",
        "ball_rms_mm": "球",
        "speed_mae": "速",
        "yaw_mae": "向",
        "stop_mae": "停",
    }
    for speed in sorted({r["target_mps"] for r in rows}):
        grid = limit_groups(section(rows, target_mps=speed))
        body = []
        for name, tests in grid.items():

            def status(v, tests=tests):
                return " ".join(
                    "✓" if s[v]["pass"] else code[s[v]["issues"].split("|")[0]] for _, s in tests
                )

            body.append([name, " ".join(str(h) for h, _ in tests), *map(status, VERS)])
        out.extend([f"## 目标 {speed:g} m/s", table(["地形", "测试点", "V1", "V2"], body)])
    (dest / "limits.md").write_text("\n\n".join(out) + "\n")


def step_comparison(trials, out):
    """只对同一种子、指令和路面跑两种积分步长的实验做逐对统计。"""
    paired = defaultdict(dict)
    for row in trials:
        flags = shlex.split(row["cmd"])[1:-2]
        require(flags[-2:] in (["--dt-ms", "1"], ["--dt-ms", "0.5"]), row["case"])
        key = (row["version"], row["seed"])
        require(flags[-1] not in paired[key], f"步长重复 {key}")
        paired[key][flags[-1]] = (flags[:-2], row)
    speeds = sorted({row["target_mps"] for row in trials})
    body = []
    for (version, seed), conditions in paired.items():
        require(len(conditions) == 2, f"步长缺项 {version} {seed}")
        require(conditions["1"][0] == conditions["0.5"][0], f"条件不符 {version} {seed}")
    for speed in [*speeds, None]:
        for v in VERS:
            group = [
                (pair["1"][1], pair["0.5"][1])
                for (version, _), pair in paired.items()
                if version == v and (speed is None or pair["1"][1]["target_mps"] == speed)
            ]
            both = [p for p in group if all(x["pass"] for x in p)]
            body.append(
                [
                    f"{speed:g}" if speed is not None else "全部",
                    v.upper(),
                    f"{len(both)}/{len(group)}",
                    sum(a["pass"] and not b["pass"] for a, b in group),
                    sum(b["pass"] and not a["pass"] for a, b in group),
                    sum(not (a["pass"] or b["pass"]) for a, b in group),
                    fmt(max((r["ball_peak_mm"] for p in both for r in p), default=None)),
                ]
            )
    out += [
        "## 新尺寸与速度的双步长复验",
        (
            "每组固定种子、障碍几何、位置、运动指令和扰动设置，仅把积分步长从 1 ms 减为 0.5 ms。"
            "每个速度各有 12 组，包括左右单轮过网格或直角凸台、凹槽、凹坑，以及两条坡道连续颠簸路线。"
            "各组的高度、长度、位置和噪声可能同时变化。以下统计以组为单位，峰值列仅取两个步长都通过的组。"
        ),
        table(
            ["速度 m/s", "版本", "双过 / 组数", "仅 1 ms 过", "仅 0.5 ms 过", "双失", "双过最差峰值 mm"],
            body,
        ),
    ]


def task_report(rows, out):
    transfer = section(rows, suite="transfer")
    if transfer:
        step_comparison(transfer, out)
    approach = section(rows, suite="approach")
    if approach:
        out += [
            "## 单轮越障的速度敏感性",
            "每格 12 次。左右轮分别在 1 和 0.5 ms 步长下运行三种组合。第一种居中启动、默认障碍位置，另两种将起点提前 90 mm 或推后 130 mm，同时使用种子 2201、2202 和传感扰动。不同位置与种子同时变动，结果用于考察重复性，无法单独识别某一项的影响。",
            "![单轮速度复验](approach.png)",
        ]
        speeds, matrix = approach_matrix(approach)
        body = []
        for name, cells in matrix:
            full = [all(r["pass"] for r in s) for s in cells]
            last = full.index(False) if False in full else len(full)
            passed = [r for s in cells[:last] for r in s]
            other = [r for s in cells for r in s if not r["pass"]]
            first = Counter(r["first_violation"] for r in other)
            body.append(
                [
                    name,
                    cases([r for s in cells for r in s]),
                    fmt(speeds[last - 1], 1) if last else "—",
                    fmt(max((r["ball_peak_mm"] for r in passed), default=None)),
                    "，".join(f"{REASONS.get(k, k)} {n}" for k, n in first.most_common()) or "—",
                ]
            )
        out += [
            table(
                ["单侧障碍", "通过", "连续全过至 m/s", "这段最差峰值 mm", "所有失败的首次越限或终止"], body
            ),
            "连续全过从 1.2 m/s 起按 0.2 m/s 步进，到第一次有失败的速度之前为止。其后仍可能有通过点。表中没有实车限速含义。",
        ]
    blocks = section(rows, suite="sharp")
    if blocks:
        out += [
            "## 直角边的独立复核",
            "直角边由相邻实体箱体构成。单轮工况中另一侧为连续平面。台阶和槽壁为竖直面，轮胎与箱体的接触求解也与高度场不同。仅按相同速度、方向、尺寸、积分步长配对，不能把差异全部归因于边缘坡度。",
        ]
        reference = {(r["case"], r["version"]): r for r in section(rows, suite="limits")}
        body = []
        for kind in ("step", "groove"):
            for speed in (0.6, 1.2, 2, 3):
                for version in VERS:
                    grp = section(blocks, kind=kind, target_mps=speed, version=version)
                    primary = [r for r in grp if not r["case"].endswith(("-half", "-shift"))]
                    matched = [
                        (r, reference[r["case"], version])
                        for r in primary
                        if (r["case"], version) in reference
                    ]
                    flips = sum(r["pass"] != b["pass"] for r, b in matched)
                    body.append(
                        [
                            NAMES[kind],
                            speed,
                            version.upper(),
                            cases(primary),
                            cases([r for r, b in matched]),
                            cases([b for r, b in matched]),
                            flips,
                        ]
                    )
        out.append(
            table(["类型", "m/s", "版本", "直角边主组", "配对直角边", "配对高度场", "判定不同"], body)
        )
        alt = [r for r in blocks if r["case"].endswith(("-half", "-shift"))]
        lookup = {(r["case"], r["version"]): r for r in blocks}
        for suffix, text in (("-half", "步长减半"), ("-shift", "沿行进方向移动 33 mm")):
            tests = [r for r in alt if r["case"].endswith(suffix)]
            changed = [
                r
                for r in tests
                if r["pass"] != lookup[r["case"].removesuffix(suffix), r["version"]]["pass"]
            ]
            out.append(f"{text}复验 {cases(tests)}，相对同一箱体初始布置的判定翻转 {len(changed)} 局。")
    motion = section(rows, suite="maneuvers")
    if motion:
        out += [
            "## 急停与连续换向",
            "两条独立轨迹都从静止起步。直行急停的距离从 11 s 制动指令起，沿轮轴水平轨迹累计至首次低于 0.05 m/s 且维持 0.5 s 的起点。左右 S 弯各一次，列出较差峰值。第二转向另查 10.8～11.2 s 偏航跟踪，原 M3 偏航窗口保持 7～8.5 s。",
        ]
        body = []
        for speed in sorted({r["target_mps"] for r in motion}):
            line = [f"{speed:g}"]
            for v in VERS:
                trial = section(motion, target_mps=speed, version=v)
                (brake,) = section(trial, maneuver="brake")
                s = section(trial, maneuver="slalom")
                line.extend(
                    [
                        fmt(brake["brake_distance_m"], 3) + " / " + fmt(brake["brake_time_s"], 3),
                        cases(s),
                        fmt(max(r["ball_peak_mm"] for r in s)),
                        fmt(max(r["reverse_yaw_mae"] for r in s if r["reverse_yaw_mae"] is not None), 4),
                    ]
                )
            body.append(line)
        out.append(
            table(
                [
                    "m/s",
                    "V1 急停 m / s",
                    "S 弯",
                    "峰值 mm",
                    "换向 rad/s",
                    "V2 急停 m / s",
                    "S 弯",
                    "峰值 mm",
                    "换向 rad/s",
                ],
                body,
            )
        )
    pulses = section(rows, suite="impulses")
    if pulses:
        out += [
            "## 外力冲量",
            "5.000～5.050 s 向车架的云台支点施加世界坐标系水平矩形脉冲。恢复时间从撤力起，要求球距 ≤15 mm，速度、偏航误差各 ≤0.1，俯仰相对冲击前偏差 ≤2°，四项连续维持 0.5 s。表内为 1 ms 组，另对 ±1 和 ±3 N·s 复测半步。",
        ]
        body = []
        for axis in ("x", "y"):
            for sign in ("+", "-"):
                for v in VERS:
                    grp = [
                        r
                        for r in pulses
                        if r["version"] == v
                        and (axis + sign) in r["case"]
                        and not r["case"].endswith("half")
                    ]
                    passed = [r for r in grp if r["pass"]]
                    rec = [r["push_recovery_s"] for r in passed if r["push_recovery_s"] is not None]
                    body.append(
                        [
                            sign + axis.upper(),
                            v.upper(),
                            cases(grp),
                            "、".join(r["case"].split(axis + sign)[1] for r in passed) or "—",
                            fmt(max(rec, default=None), 3),
                            fmt(max((r["push_peak_mm"] for r in passed), default=None)),
                        ]
                    )
        out.append(
            table(
                ["方向", "版本", "通过", "通过的绝对冲量 N·s", "最慢恢复 s", "通过局 5～7 s 峰值 mm"], body
            )
        )
    unknown = section(rows, suite="uncertainty")
    if unknown:
        out += [
            "## 未告知控制器的参数变化",
            "逐项改变盘内均布质量、轮地或球盘摩擦系数。控制器和估计器始终从无扰动的名义参数计算增益。表内列出通过的全部测试点。",
        ]
        body = []
        for kind, factor in ((k, f) for k in ("flat", "uphill", "rough") for f in ("kg", "wheel", "ball")):
            tests = [r for r in unknown if r["kind"] == kind and "-" + factor in r["case"]]
            line = [
                {"flat": "平地转弯", "uphill": "上坡 8°", "rough": "连续颠簸 10 mm"}[kind],
                {"kg": "附加质量 kg", "wheel": "轮地 μ", "ball": "球盘 μ"}[factor],
            ]
            for v in VERS:
                usable = [
                    r["case"].split("-" + factor)[-1] for r in tests if r["version"] == v and r["pass"]
                ]
                line.append("、".join(usable) or "—")
            body.append(line)
        out.append(table(["地形", "变量", "V1 通过点", "V2 通过点"], body))
    routes = section(rows, suite="routes")
    if routes:
        out += [
            "## 起坡、下坡和连续颠簸",
            "坡脚凸台、上坡横槽、左右交错坑、下坡两周期起伏连续通过。0.8 m/s 用 4 m 路段，其余用 6 m 路段。下表每格按 5、10、15、20 mm 逐挡给出判定，✓ 通过，× 失败。",
        ]
        body = []
        for speed in sorted({r["target_mps"] for r in routes}):
            for version in VERS:
                line = [f"{speed:g}", version.upper()]
                for grade in (4, 8, 12, 16):
                    grp = section(routes, version=version, grade_deg=grade, target_mps=speed)
                    line.append(
                        " ".join(
                            "✓" if r["pass"] else "×" for r in sorted(grp, key=lambda r: r["amplitude_m"])
                        )
                    )
                body.append(line)
        out.append(table(["m/s", "版本", "4°", "8°", "12°", "16°"], body))


def summary_report(rows, pairs, checks, dest, baseline):
    out = [
        "# TrayBot 路面与运动对照",
        f"本批两版均使用 `--stabilization {rows[0]['stabilization']}`。",
        "[打开离线曲线](index.html) · [全部原始指标](summary.csv) · [成对共同窗口](common.csv) · [计划与命令](plan.json) · [核对记录](verification.json)",
        (
            f"本批共 {checks['runs']} 局，{checks['pairs']} 对。每对使用相同实体模型、初态、采样设置、指令与噪声种子。"
            f"逐局核对模型及回放 SHA-256，独立读取 {checks['samples']:,} 个物理步复算球距、四路力矩、速度与偏航窗口及停车误差。逐帧比对指令，检查执行器下发时的转速限幅与半步保持。"
            "V1 是经典控制，V2 在同一内环上换用 100 Hz 线性 MPC，没有地形预览。"
        ),
        "判定要求全释放运行 16 s、双轮越过特征段、单轮障碍或坑洞按指定轮迹命中，且不脱离地图、触框、落球、触地、超过 35° 或人工干预。球距为托盘局部平面到中心的距离，RMS ≤30 mm，峰值 ≤100 mm。速度和偏航平均绝对误差各 ≤0.1 m/s、0.1 rad/s，窗口分别为 4.5～5.8 s 和 7～8.5 s，末 1 s 平均绝对车速 ≤0.05 m/s。判定用完整精度。网格和极限测试有重复对照，不将它们合并估算实际道路成功概率。",
    ]
    groups = list(dict.fromkeys(r["suite"] for r in rows))
    body = []
    for suite in groups:
        trials = section(rows, suite=suite)
        together = section(pairs, suite=suite)
        line = [GROUPS[suite]]
        for v in VERS:
            sub = section(trials, version=v)
            success = [r for r in sub if r["pass"]]
            metric = " / ".join(
                fmt(mean(r[k] for r in success)) if success else "—"
                for k in ("ball_rms_mm", "ball_peak_mm")
            )
            line += [cases(sub), metric, fmt(mean(p[v + "_rms_mm"] for p in together))]
        line.append(f"{sum(p['v1_pass'] and p['v2_pass'] for p in together)}/{len(together)}")
        body.append(line)
    out += [
        "## 完成情况",
        "每版的成功局列是完整通过局各自的球距 RMS 与峰值的算术平均，单位 mm。共同 RMS 包含失败局，在同一工况两版都还存活的区间分别计算 RMS，再按工况平均。先看通过数，避免把提前失败带来的小误差当作优势。",
        table(
            [
                "测试组",
                "V1 通过",
                "成功 RMS / 峰",
                "共同 RMS",
                "V2 通过",
                "成功 RMS / 峰",
                "共同 RMS",
                "双双通过",
            ],
            body,
        ),
    ]
    center = []
    for suite in ("nominal", "routes", "approach"):
        group = section(rows, suite=suite, target_mps=1.2)
        if not group:
            continue
        for v in VERS:
            batch = section(group, version=v)
            measured = [r for r in batch if r["entry_s"] is not None]
            if not measured:
                continue
            center.append(
                [
                    GROUPS[suite],
                    v.upper(),
                    cases(batch),
                    f"{len(measured)}/{len(batch)}",
                    fmt(mean(r["local_ball_rms_mm"] for r in measured)),
                    fmt(max(r["local_ball_peak_mm"] for r in measured)),
                    *(
                        f"{mean(r[f'local_inside_{mm}_fraction'] for r in measured):.1%}"
                        for mm in (5, 10, 15, 30)
                    ),
                ]
            )
    if center:
        out += [
            "## 只看 1.2 m/s 的过障时段",
            (
                "从任一轮距障碍首端一个轮半径起，至两轮均驶离末端一个轮半径后 0.5 s。"
                "两版按各自实际到达时间截取。对进入该区间的各局等权平均 RMS 和盘心附近时间占比，"
                "峰值取最坏一局，单位 mm。提前终止只统计实际走过的区间。通过列仍按完整任务计分。"
            ),
            table(
                ["路况", "版", "通过", "已进入", "RMS", "峰值", "≤5 mm", "≤10 mm", "≤15 mm", "≤30 mm"],
                center,
            ),
        ]
    core = [r for r in rows if r["suite"] in COMPARISON]
    if core:
        out += [
            "## 常规、复合、几何、扰动和分辨率复验",
            "以下五组与极限探索分开。初始扰动使用种子 0～19，包含姿态、偏球、光幕时延、抖动、丢帧和边缘误差。留出组使用独立种子 1100～1119。",
        ]
        for v in VERS:
            sub = section(core, version=v)
            worst = max(sub, key=lambda r: r["ball_peak_mm"])
            speed = max(sub, key=lambda r: r["speed_mae"] or 0)
            out.append(
                f"{v.upper()} 完成 {cases(sub)}。最大球距 {worst['ball_peak_mm']:.3f} mm，出现在 `{worst['case']}`。"
                f"最大车速窗口误差 {speed['speed_mae']:.7f} m/s，出现在 `{speed['case']}`。"
            )
        body = []
        for group in COMPARISON:
            for v in VERS:
                sub = section(core, suite=group, version=v)
                if not sub:
                    continue
                body.append(
                    [
                        GROUPS[group],
                        v.upper(),
                        cases(sub),
                        *[
                            fmt(max((r[k] for r in sub if r[k] is not None), default=None), 4)
                            for k in (
                                "ball_rms_mm",
                                "ball_peak_mm",
                                "speed_mae",
                                "yaw_mae",
                                "stop_mae",
                                "local_speed_mae",
                                "last_second_ball_rms_mm",
                            )
                        ],
                        fmt(mean(r["inside_15_fraction"] for r in sub) * 100) + "%",
                    ]
                )
        out += [
            table(
                [
                    "组",
                    "版",
                    "通过",
                    "最差 RMS",
                    "最差峰值",
                    "车速",
                    "偏航",
                    "停车",
                    "局部车速误差",
                    "末秒 RMS",
                    "平均 15 mm 内",
                ],
                body,
            ),
            "局部误差从任一轮距障碍首端一个轮半径开始，至两轮都超过末端一个半径后 0.5 s。该窗口独立于验收窗口，能看见短时冲击。球距单位 mm，车速单位 m/s，偏航单位 rad/s。",
        ]
    nominal = section(rows, suite="nominal")
    if nominal:
        body = []
        for suite in ("nominal", "combined", "disturbed", "holdout", "maneuvers", "routes"):
            for v in VERS:
                sub = section(rows, suite=suite, version=v)
                if not sub:
                    continue
                wins = [r for r in sub if r["pass"]]
                if wins:
                    body.append(
                        [
                            GROUPS[suite],
                            v.upper(),
                            cases(sub),
                            *[
                                fmt(mean(r[f"inside_{mm}_fraction"] for r in wins) * 100) + "%"
                                for mm in (5, 10, 15, 30)
                            ],
                        ]
                    )
        out += [
            "## 球在中心附近的时间",
            "各通过局按完整 16 s 逐步统计，再对工况取平均。包含起步和最终停车，单次冲击另看局部峰值和回中时间。",
            table(["测试组", "版本", "通过", "≤5 mm", "≤10 mm", "≤15 mm", "≤30 mm"], body),
        ]
        out += ["## 1.2 m/s 常规路况", "![代表工况的真实球距](curves.png)"]
        body = []
        norm = section(nominal, target_mps=1.2)
        for l, r in zip(norm[::2], norm[1::2]):
            line = [label(l)]
            for sample in (l, r):
                line.extend(
                    [
                        fmt(sample["ball_rms_mm"]) + " / " + fmt(sample["ball_peak_mm"]),
                        fmt(sample["recovery_15_s"], 3) if sample["kind"] != "flat" else "—",
                        fmt(sample["local_speed_min"]) + "～" + fmt(sample["local_speed_max"]),
                    ]
                )
            body.append(line)
        out.append(
            table(
                ["地形", "V1 RMS / 峰 mm", "回中 s", "局部车速", "V2 RMS / 峰 mm", "回中 s", "局部车速"],
                body,
            )
        )
        out.append(
            "回中按离开特征段后首次距中心不超 15 mm 且保持至少 0.5 s 的起点算。零表示从驶离时刻已经满足。"
        )
    if baseline:
        body = []
        for suite in groups:
            for v in VERS:
                old = section(baseline, suite=suite, version=v)
                if not old:
                    continue
                new = section(rows, suite=suite, version=v)
                require(len(old) == len(new), "原版缺少配对")
                for a, b in zip(old, new):
                    require(
                        a["case"] == b["case"] and a["model_sha256"] == b["model_sha256"], "原版工况不匹配"
                    )
                body.append(
                    [
                        GROUPS[suite],
                        v.upper(),
                        cases(old),
                        cases(new),
                        sum(not a["pass"] and b["pass"] for a, b in zip(old, new)),
                        sum(a["pass"] and not b["pass"] for a, b in zip(old, new)),
                    ]
                )
        out += [
            "## 同一地形下的改进前后",
            f"原版用 `--stabilization {baseline[0]['stabilization']}`，改进版使用 `{rows[0]['stabilization']}`。",
            table(["组", "版", "原版", "改进版", "失败变通过", "通过变失败"], body),
        ]
        if (dest / "before_after.png").is_file():
            out.append("![同指令下的对照](before_after.png)")
    task_report(rows, out)

    limits = section(rows, suite="limits")
    if limits:
        write_limits(limits, dest)
        out += [
            "## 扫描到失败的工况",
            "步长、速度、方向和尺寸预先写入 plan.json。所有预设点都已计入，失败后仍继续扫更大幅值。每个点均为独立的静止起步。下表为各速度下通过数，不能把最大通过点解释为连续安全上限。",
            table(
                ["类型", "版本", "0.6 m/s", "1.2 m/s", "2 m/s", "3 m/s"],
                [
                    [
                        name,
                        v.upper(),
                        *[
                            cases(section(limits, version=v, kind=k, target_mps=s))
                            for s in (0.6, 1.2, 2, 3)
                        ],
                    ]
                    for k, name in NAMES.items()
                    if k != "route"
                    for v in VERS
                ],
            ),
            "[每个测试点的判定和首项原因](limits.md)",
            "![极限图](limits.png)",
        ]
    out += ["## 全量核对与失败解释"]
    failed = [r for r in rows if not r["pass"]]
    if failed:
        reason_table = []
        for suite in groups:
            for v in VERS:
                sub = section(failed, suite=suite, version=v)
                if not sub:
                    continue
                c = Counter(r["issues"].split("|")[0] for r in sub)
                reason_table.append(
                    [
                        GROUPS[suite],
                        v.upper(),
                        str(len(sub)),
                        "，".join(f"{REASONS[k]} {count}" for k, count in c.most_common()),
                        fmt(min(r["duration_s"] for r in sub), 3),
                    ]
                )
        out += [
            table(["组", "版", "失败数", "首项原因", "最短存活 s"], reason_table),
            "失败局的首项按物理终止、未通过路段、球位、车速、偏航、停车的顺序归类。多项超限见 summary.csv 的 issues。若物理仿真跑足 16 s，按完整窗口结算，不把超限解释为机械倒地。",
        ]
        if any(r["suite"] not in EXPLORATORY for r in failed):
            out += [
                "### 非极限组未通过清单",
                table(
                    ["组", "版", "工况", "问题"],
                    [
                        [
                            GROUPS[r["suite"]],
                            r["version"].upper(),
                            r["case"],
                            "、".join(REASONS[k] for k in r["issues"].split("|")),
                        ]
                        for r in failed
                        if r["suite"] not in EXPLORATORY
                    ],
                ),
            ]
    out += [
        "## 机械与计算负荷",
        "四路顺序固定为左轮、右轮、俯仰、横滚。表内包括失败局，逐列取单局最大值，正机械功为四路正功之和。计算时间为多进程并发无窗口实验，GUI 实时率须单独测量。",
    ]
    body = []
    for suite in groups:
        for v in VERS:
            sub = section(rows, suite=suite, version=v)

            def highest(k, sub=sub):
                return max((r[k] for r in sub if r[k] is not None), default=None)

            def list4(prefix):
                return " / ".join(fmt(highest(prefix + "_" + m + "_Nm"), 3) for m in "LRPT")

            body.append(
                [
                    GROUPS[suite],
                    v.upper(),
                    list4("peak"),
                    list4("rms"),
                    fmt(highest("saturation_fraction") * 100),
                    fmt(highest("positive_J"), 1),
                    fmt(highest("max_tilt_deg"), 2),
                    " / ".join(fmt(highest(f"step_{k}_us"), 1) for k in ("p50", "p95", "p99")),
                ]
            )
    out += [
        table(["组", "版", "峰值 N·m", "RMS N·m", "限幅 %", "正功 J", "倾角 °", "单步 P50/95/99 μs"], body)
    ]
    for name, sub in [("常规路况", nominal), ("全部路况", rows)]:
        if not sub:
            continue
        out.append(f"### {name}的选型包络")
        body = []
        for k, desc in [
            ("lean_rad", "车身偏角 rad"),
            ("body_rad_s", "车身角速度 rad/s"),
            ("body_rad_s2", "车身角加速度 rad/s²"),
            ("axle_m_s2", "轮轴加速度 m/s²"),
            ("pivot_m_s2", "支点加速度 m/s²"),
            ("ball_force_N", "球接触力 N"),
            ("joint_rad", "云台角度 rad"),
            ("joint_rad_s", "云台角速度 rad/s"),
            ("joint_rad_s2", "云台角加速度 rad/s²"),
        ]:
            key = "exceeded_s_" + k
            worst = max(sub, key=lambda r: r["peak_" + k])
            body.append(
                [
                    desc,
                    fmt(worst["peak_" + k], 3),
                    sum(r[key] > 0 for r in sub),
                    fmt(max(r[key] for r in sub), 4),
                    worst["version"].upper() + " " + worst["case"],
                ]
            )
        out.append(table(["指标", "峰值", "超包络局数", "单局最长累计 s", "峰值工况"], body))
    out.append(
        "驱动按实际轮速执行连续力矩限制，未调用短时峰值。选型包络来自 traybot.json 的 sizing_only。冲击峰值受接触刚度、时间步长和空间网格影响。超出包络须重新核算承载与疲劳余量。闭环完成任务不能证明实体机构满足载荷要求。"
    )
    mpc = section(rows, version="v2")
    status = ["solved", "waiting", "no_measurement", "stale", "timeout", "invalid", "no_solution"]
    t = [int(sum(r["mpc_" + key] for r in mpc)) for key in status]
    out += [
        "### MPC 可用性",
        table(["求解成功", "初始等待", "观测不可用或保护", "过期", "超时", "无效", "无解"], [t]),
        (
            f"共 {sum(t)} 个外环周期，回退计数 {int(sum(r['fallback'] for r in mpc))}，"
            f"占 {100 * sum(r['fallback'] for r in mpc) / sum(t):.3f}%。"
            "无窗口不限速批量测试不使用墙钟强制截止。每次求解、各约束松弛量和判定可在 mpc.csv 中核对。"
            "机械功和求解统计、失载时间、球离盘高度、单轮滑移、碰撞部件及逐项失败原因见单局 metrics.json、events.csv 和 telemetry.csv。"
        ),
        "### 核对任一工况",
        "在离线页面选中一行，展开复现实验并复制命令。保留运行目录时也可按下例重新积分，检查首次偏离。证据目录采用 `测试组/版本/工况`。",
    ]
    demo = next(
        (
            r
            for r in rows
            if r["case"] == "rough-10-both-v1.2-l6" and r["suite"] == "nominal" and r["version"] == "v2"
        ),
        rows[0],
    )
    out.append(
        f"```bash\n{present(demo)}\n./build/traybot replay --run {shlex.quote(str(demo['dir']))} --verify\n```"
    )
    (dest / "report.md").write_text("\n\n".join(out) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--baseline", type=Path)
    args = parser.parse_args()
    if not args.root.resolve().is_relative_to(Path("run").resolve()):
        parser.error("报告须在 run/ 下生成")
    rows = read_rows(args.root)
    baseline = read_rows(args.baseline) if args.baseline else None
    pairs, proof = compare(rows, args.root)
    plots(rows, args.root, baseline)
    summary_report(rows, pairs, proof, args.root, baseline)
    print(proof)
    print(args.root / "report.md", args.root / "index.html")


if __name__ == "__main__":
    main()
