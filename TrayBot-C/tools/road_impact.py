#!/usr/bin/env python3
"""从测量日志复算球盘载荷，并分离凸台位置与扰动对评分结果的影响。"""

import argparse
import itertools
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from road_report import cases, csv_file, read_rows, require, section, table
from traces import open_trace

FIELDS = ("t_us", "end_us", "force", "normal_L", "normal_R", "forward", "ball_x", "ball_y")
SHIFTS = (-600, -300, -90, 0, 130, 300, 600)


def data(row):
    path = row["dir"] / "telemetry.csv"
    with open_trace(path) as source:
        names = source.readline().decode().strip().split(",")
        return np.loadtxt(source, delimiter=",", usecols=[names.index(c) for c in FIELDS], unpack=True)


def measure(row):
    start, end, force, left, right, speed, x, y = data(row)
    dt = int(end[0])
    require(
        dt in (500, 1000)
        and np.array_equal(start, np.arange(len(end)) * dt)
        and np.all(end - start == dt)
        and abs(end[-1] - row["duration_s"] * 1e6) < 1e-4,
        row["case"],
    )
    radius = np.hypot(x, y) * 1000
    require(
        abs(radius.max() - row["ball_peak_mm"]) < 1e-6
        and abs(force.max() - row["peak_ball_force_N"]) < 1e-6
        and abs(max(left.max(), right.max()) - row["normal_N"]) < 1e-6,
        row["case"],
    )
    cap = json.loads((row["dir"] / "manifest.json").read_text())["config"]["sizing_only"]["ball_force_cap"]
    ms = dt / 1000
    require(
        cap == 2 and abs(np.count_nonzero(force > cap) * ms - row["exceeded_s_ball_force_N"] * 1000) < 1e-6,
        row["case"],
    )
    width = 10000 // dt
    average = np.convolve(force, np.full(width, 1 / width), mode="valid")
    # 速度真值在每步结束时记录。固定窗口与原生程序相同，用前一帧作为区间起点。
    err = np.abs(speed - row["target_mps"])
    sel = (end >= 4500000) & (end < 5800000)
    require(abs(err[sel].mean() - row["speed_mae"]) < 1e-8, row["case"])
    inside = (end >= row["entry_s"] * 1e6 - 0.01) if row["entry_s"] is not None else np.zeros_like(sel)
    # 把固定窗口内的积分分成进场前、进场后两部分。两者分母同为整个窗口的样本数。
    pre = np.sum(err[sel & ~inside]) / sel.sum()
    post = np.sum(err[sel & inside]) / sel.sum()
    result = {
        k: row[k]
        for k in (
            "suite",
            "version",
            "case",
            "kind",
            "surface",
            "seed",
            "start_m",
            "target_mps",
            "entry_s",
            "entry_mps",
            "clear_s",
            "pass",
            "issues",
            "end",
            "speed_mae",
            "local_speed_mae",
            "ball_rms_mm",
            "ball_peak_mm",
            "wheel_unload_ms",
        )
    }
    result.update(
        dt_ms=ms,
        peak_N=float(force.max()),
        peak_at_s=float(start[np.argmax(force)] / 1e6),
        over_cap_ms=ms * np.count_nonzero(force > cap),
        left_N=float(left.max()),
        right_N=float(right.max()),
        peak_average_10ms_N=float(average.max()),
        above_cap_integral_Ns=float(np.maximum(force - cap, 0).sum() * dt / 1e6),
        pre_entry_contribution=float(pre),
        post_entry_contribution=float(post),
        inside_window_ms=ms * np.count_nonzero(sel & inside),
    )
    if row["suite"] == "phase":
        result["shift_mm"] = round((row["start_m"] - 2 * row["target_mps"]) * 1000)
    else:
        result["shift_mm"] = None
    return result


def phase_table(results, plt, out):
    from matplotlib.colors import ListedColormap

    trial = section(results, suite="phase")
    speeds = sorted({r["target_mps"] for r in trial})
    require(len(trial) == len(speeds) * len(SHIFTS) * 8 and len(speeds) > 0, "凸台位置对照数据不全")
    body = []
    for v in speeds:
        sub = section(trial, target_mps=v)
        line = [f"{v:g}"]
        for version in ("v1", "v2"):
            rows = section(sub, version=version)
            line += [
                cases(rows),
                sum(r["issues"] == "speed_mae" for r in rows),
                f"{max(r['ball_peak_mm'] for r in rows):.1f}",
                f"{max(r['local_speed_mae'] for r in rows if r['local_speed_mae'] is not None):.3f}",
            ]
        body.append(line)
    out += [
        "## 同一凸台，改变入射位置",
        "左轮上 10 mm 高、240 mm 长的凸台。分别用 10 mm 过渡的高度场和直角箱体，平地段从同一位置出发。各车速下，起点取 2 × 目标车速对应的米数，再平移 −600、−300、−90、0、130、300、600 mm。每个位置分别跑默认初态和 2201 号扰动组合。后者同时扰动初态与光幕，不能据此进一步归因到单个噪声源。全组 1 ms 物理步，评分窗口未变。",
        "每版每速度 28 局。仅速度指只因车速 MAE 超出 0.1 m/s 而失败的局数。球峰值取所有样本最大偏心，单位 mm。局部车速误差列取障碍附近最大单局 MAE，单位 m/s。局部窗口涵盖进入到驶离后 0.5 s，独立于原验收窗口。",
        table(
            [
                "m/s",
                "V1 通过",
                "仅速度",
                "球峰值",
                "局部车速误差",
                "V2 通过",
                "仅速度",
                "球峰值",
                "局部车速误差",
            ],
            body,
        ),
        "![凸台到达时间与结果](phase.png)",
    ]
    sample = section(trial, version="v2", target_mps=1.8, surface="hfield", seed=0)
    out += [
        "### 速度超限发生在哪一段",
        (
            "取 V2、1.8 m/s、高度场、默认初态，只平移凸台。车速误差单位 m/s。提前布置时，撞台后的速度损失有更多落入固定窗口。"
            "只看固定窗口会遗漏较晚发生的冲击，因此同时给出完整障碍附近的误差。原评分和整局结论保持不变。"
        ),
        table(
            [
                "偏移 mm",
                "进场 s",
                "窗口内进场后 ms",
                "进场前贡献",
                "进场后贡献",
                "窗口 MAE",
                "局部 MAE",
                "球峰值 mm",
            ],
            [
                [
                    r["shift_mm"],
                    f"{r['entry_s']:.3f}",
                    f"{r['inside_window_ms']:.0f}",
                    f"{r['pre_entry_contribution']:.5f}",
                    f"{r['post_entry_contribution']:.5f}",
                    f"{r['speed_mae']:.5f}",
                    f"{r['local_speed_mae']:.5f}",
                    f"{r['ball_peak_mm']:.2f}",
                ]
                for r in sample
            ],
        ),
    ]
    fig, axes = plt.subplots(4, 2, figsize=(12, 14), layout="constrained")
    palette = ListedColormap(["#d7efe6", "#fae4b5", "#ffd9d4", "#d6d5e9"])
    for i, (surface, seed) in enumerate(itertools.product(("hfield", "box"), (0, 2201))):
        for j, version in enumerate(("v1", "v2")):
            ax = axes[i, j]
            rows = section(trial, version=version, surface=surface, seed=seed)
            field = np.zeros((len(speeds), len(SHIFTS)))
            for y, v in enumerate(speeds):
                for x, shift in enumerate(SHIFTS):
                    (r,) = section(rows, target_mps=v, shift_mm=shift)
                    field[y, x] = (
                        0
                        if r["pass"]
                        else 1
                        if r["issues"] == "speed_mae"
                        else 2
                        if r["end"] == "time"
                        else 3
                    )
                    ax.text(
                        x, y, f"{r['speed_mae']:.4f}", va="center", ha="center", color="#133642", size=9
                    )
            ax.imshow(field, cmap=palette, vmin=0, vmax=3, aspect="auto")
            ax.set_xticks(range(len(SHIFTS)), SHIFTS)
            ax.set_yticks(range(len(speeds)), [f"{v:.1f}" for v in speeds])
            ax.set_xlabel("相对起点偏移  /  mm")
            ax.set_ylabel("目标速度  /  m/s")
            ax.set_title(
                f"{version.upper()}   {'直角箱体' if surface == 'box' else '高度场'}   ·   {'默认初态' if seed == 0 else '初态与传感扰动 2201'}",
                loc="left",
                color="#123647",
            )
            for spine in ax.spines.values():
                spine.set_visible(False)
    from matplotlib.patches import Patch

    labels = ["通过", "仅车速超限", "其他指标超限", "提前终止"]
    fig.suptitle("左轮撞台   /   每格数字为 4.5～5.8 s 车速 MAE（m/s）", color="#123647", size=17)
    fig.legend(
        handles=[Patch(facecolor=c, label=k) for c, k in zip(palette.colors, labels)],
        loc="outside lower center",
        ncol=4,
        frameon=False,
    )
    return fig


def pulses(rows, results, plt, out):
    # 用连续颠簸的网格、步长交叉对照，区分冲击峰值与持续载荷。
    group = section(results, suite="resolution", kind="rough")
    info = []
    for label, title in [
        ("base", "1 ms，10 mm"),
        ("half", "0.5 ms，10 mm"),
        ("fine", "1 ms，5 mm"),
        ("both", "0.5 ms，5 mm"),
    ]:
        for version in ("v1", "v2"):
            key = f"rough-10-both-v1.2-{label}"
            (r,) = section(group, case=key, version=version)
            info.append(
                [
                    title,
                    version.upper(),
                    f"{r['peak_N']:.2f}",
                    f"{r['peak_average_10ms_N']:.2f}",
                    f"{r['over_cap_ms']:.1f}",
                    f"{r['above_cap_integral_Ns']:.4f}",
                    f"{max(r['left_N'], r['right_N']):.0f}",
                    f"{r['ball_peak_mm']:.2f}",
                ]
            )
    out += [
        "## 冲击和离散误差",
        "从 1.2 m/s 连续颠簸中取两种纵向网格与两种积分步长。每局同一段 6 m 路面，包含 10 mm 凸台、凹槽、左右坑和起伏路。前两列力为原始力模峰值、任一连续 10 ms 的最大平均力模，单位 N。超限积分采用 ∫max(F − 2 N, 0)dt，单轮轮载列为左右轮中最大的法向接触力。力的积分只描述标量载荷，不能当作球的动量变化。时间均为全局累计。",
        table(
            [
                "步长、纵向网格",
                "版",
                "峰值 N",
                "10 ms 均值 N",
                "超 2 N 的 ms",
                "超限积分 N·s",
                "单轮轮载 N",
                "球距峰值 mm",
            ],
            info,
        ),
        "![球盘载荷](contact.png)",
    ]
    fig, axes = plt.subplots(3, 2, figsize=(12, 7.2), layout="constrained", sharex="col", sharey="row")
    for j, v in enumerate(("v1", "v2")):
        for label, color in (("base", "#bb6619"), ("half", "#017d78")):
            (r,) = section(rows, suite="resolution", case=f"rough-10-both-v1.2-{label}", version=v)
            t, end, force, left, right, _speed, x, y = data(r)
            dt = end[0] / 1000
            for i, signal in enumerate([np.maximum(left, right), force, np.hypot(x, y) * 1000]):
                axes[i, j].plot(
                    (t if i < 2 else end) / 1e6, signal, label=f"{dt:g} ms", color=color, lw=1.25
                )
        axes[0, j].set_title(f"{v.upper()}   ·   10 mm 连续颠簸", loc="left")
        axes[0, j].legend(frameon=False, loc="upper right")
        axes[1, j].axhline(2, color="#bc4762", ls="--", lw=1)
        axes[2, j].axhline(15, color="#6e848c", ls="--", lw=1)
        axes[2, j].set(xlim=(5, 11), xlabel="仿真时间  /  s")
        for ax in axes[:, j]:
            ax.set_ylim(bottom=0)
            ax.grid(alpha=0.15)
            ax.spines[["top", "right"]].set_visible(False)
    for ax, tag in zip(axes[:, 0], ["两轮较大法向力  /  N", "球接触力  /  N", "球距  /  mm"]):
        ax.set_ylabel(tag)
    fig.suptitle("轮地冲击、球盘接触与回中   /   虚线标记 2 N 与 15 mm", color="#123647", size=16)
    return fig


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--phase", required=True, type=Path)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--jobs", type=int, default=4)
    a = p.parse_args()
    if not a.out.resolve().is_relative_to(Path("run").resolve()) or a.jobs < 1:
        p.error("指定 run/ 下新目录和正并发数")
    original = read_rows(a.root)
    extra = read_rows(a.phase)
    require({r["suite"] for r in extra} == {"phase"}, "需要单独的位置对照组")

    # 原批次中已有的条件在新批次再测。复用的工况不视为独立抽样。
    def paired(r):
        return (r["version"], r["seed"], r["model_sha256"], r["target_mps"])

    prior = {
        paired(r): r["replay_sha256"]
        for r in original
        if r["suite"] == "approach"
        and r["kind"] == "step"
        and r["side"] == "left"
        and r["case"].endswith("-dt1")
    }
    overlap = [r for r in extra if paired(r) in prior]
    require(
        len(overlap) == 48 and all(r["replay_sha256"] == prior[paired(r)] for r in overlap),
        "重叠工况的模型、种子或回放与原批次不符",
    )
    rows = [r for r in original if r["suite"] in ("nominal", "resolution")] + extra
    a.out.mkdir(parents=True, exist_ok=False)
    with ProcessPoolExecutor(max_workers=a.jobs) as pool:
        results = list(pool.map(measure, rows, chunksize=3))
    csv_file(a.out / "impacts.csv", results)
    import matplotlib as mpl

    mpl.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties

    font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if font.exists():
        plt.rcParams["font.family"] = FontProperties(fname=str(font)).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    normal = section(results, suite="nominal")
    out = [
        "# 凸台位置、通过条件与球盘冲击",
        (
            f"本表从 [逐局数据](impacts.csv) 汇总。常规 {len(normal)} 局中有 {sum(r['peak_N'] > 2 for r in normal)} 局超过原非冲击选型假设 2 N，"
            f"最大 {max(r['peak_N'] for r in normal):.2f} N。对照原始接触力模、左右轮法向力、偏心峰值、超限时长及速度评分，复算 {len(results)} 局。"
            "2 N 用于选型复核，超限是机械风险提示。未放宽原整车验收条件，未据此改变控制参数。"
        ),
        f"附加试验共 {len(extra)} 局，其中 {len(overlap)} 局与原速度扫描的实体模型、种子及回放逐项一致。两批单独统计。",
    ]
    fig = pulses(rows, results, plt, out)
    fig.savefig(a.out / "contact.png", dpi=160)
    plt.close(fig)
    fig = phase_table(results, plt, out)
    fig.savefig(a.out / "phase.png", dpi=160)
    plt.close(fig)
    out.append(
        "4.5～5.8 s 窗口内，以首轮距凸台起点一个轮半径时为界。"
        "impacts.csv 的 pre_entry_contribution 与 post_entry_contribution 是进场前后各段绝对误差积分除以整个评分窗口时长，两者之和等于该局速度 MAE。"
        "进场时刻是几何标志，不能当作轮胎首次碰撞时刻。结果只对固定路形、位置、入射方向和传感组合有效。"
    )
    (a.out / "report.md").write_text("\n\n".join(out) + "\n")
    print(len(results), "verified", a.out / "report.md")


if __name__ == "__main__":
    main()
