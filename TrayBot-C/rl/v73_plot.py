"""Rebuild the two figures from the archived tables. No simulator or GPU needed."""

import csv
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
from matplotlib import font_manager
from matplotlib import pyplot as plt

INK, SEA, AMBER, GREY = "#183048", "#037d76", "#b55819", "#5d6f82"


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f, delimiter="\t"))


def setup():
    path = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if path.exists():
        font_manager.fontManager.addfont(path)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=path).get_name()
    plt.rcParams.update(
        {
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.spines.left": False,
            "axes.edgecolor": "#d7dfe3",
            "axes.axisbelow": True,
            "xtick.color": GREY,
            "ytick.color": GREY,
            "axes.titlecolor": INK,
            "text.color": INK,
            "font.size": 10,
        }
    )


def curves(root, out):
    base, *a = read(root / "stage1/screen.tsv")
    b = read(root / "stage2/screen.tsv")
    boundary = int(a[-1]["batch"]) * 6144 / 1e6
    panels = [
        ("stand", "站立抗扰通过数 / 24", 24, None),
        ("low", "0.3 m/s 直行速度 MAE · m/s", 0, 0.10),
        ("mid", "1.2 m/s 直行速度 MAE · m/s", 0, 0.10),
        ("high", "高速直行通过数 / 3", 3, None),
        ("slalom", "双向 S 弯通过数 / 10", 10, None),
        ("brake", "急停通过数 / 5", 5, None),
        ("net_mm", "128 秒驻车净位移 · mm", 0, 10),
        ("pitch", "驻车俯仰标准差 · °", 0, 0.20),
        ("roll", "驻车横滚标准差 · °", 0, None),
        ("mid_rms", "1.2 m/s 直行球距 RMS · mm", 0, None),
        ("finished", "驾驶完赛数 / 20", 20, None),
        ("passed", "驾驶通过数 / 20", 20, None),
    ]
    fig, axes = plt.subplots(4, 3, figsize=(14, 12))
    fig.subplots_adjust(left=0.061, right=0.974, top=0.887, bottom=0.082, hspace=0.62, wspace=0.235)
    fig.text(0.04, 0.955, "V7.3   |   单种子开发回归", size=22, weight="bold")
    fig.text(
        0.04,
        0.922,
        "D250  ·  1 ms  ·  无探索   /   横轴为累计训练步数（百万）   /   浅色区域为第一阶段",
        color=GREY,
        size=12,
    )
    for ax, (key, title, top, limit) in zip(axes.flat, panels, strict=True):
        ax.set_title(title, loc="left", fontsize=12, pad=9)
        ax.grid(axis="y", color="#e4e9ed")
        ax.axvspan(0, boundary, color="#f0f4f7")
        ax.axhline(float(base[key]), linestyle="--", lw=1.4, c=GREY, label="V7.2 末批")
        if limit:
            ax.axhline(limit, linestyle=":", lw=1.8, c=AMBER)
        for data, offset in [(a, 0), (b, boundary)]:
            steps = [offset + int(r["batch"]) * 6144 / 1e6 for r in data]
            ys = [
                float(r[key])
                if r[key] and (key not in ("net_mm", "pitch", "roll") or float(r["park_s"]) == 128)
                else np.nan
                for r in data
            ]
            ax.plot(steps, ys, "o-", lw=2, ms=4, color=SEA)
        ax.set_xlim(-0.2, 40.6)
        ax.set_xticks([0, 10, 20, 30, 40])
        if top:
            ax.set_ylim(-0.03 * top, 1.06 * top)
            ax.set_yticks([0, top // 2, top])
        elif key == "net_mm":
            ax.set_yscale("log")
        else:
            ax.set_ylim(bottom=0)
    fig.text(
        0.05,
        0.026,
        "绿色实线为 V7.3，灰色虚线为 V7.2，橙色点线为门槛。净位移采用对数轴。未跑满的驻车和未进入的评分窗留空。",
        size=11,
        color=GREY,
    )
    fig.savefig(out / "curves.png", dpi=145)
    plt.close(fig)


def trim(root, out):
    fig, axes = plt.subplots(1, 2, figsize=(13, 5))
    fig.subplots_adjust(left=0.063, right=0.977, top=0.78, bottom=0.22, wspace=0.16)
    fig.text(0.04, 0.90, "理想匀速直行时的单轮力矩请求", size=19, weight="bold")
    for ax, (path, title) in zip(
        axes, [("calibration/legacy.tsv", "V7.2"), ("stage2/trim.tsv", "V7.3")], strict=True
    ):
        rows = read(root / path)
        ax.set_title(title, loc="left")
        ax.axhline(0, c=AMBER, lw=1.3, ls="--")
        ax.grid(axis="both", color="#e4e9ed")
        for h in range(630, 1031, 100):
            for mode in ["fixed_mass", "linear_density"]:
                r = [s for s in rows if s["height"] == str(h) and s["mode"] == mode]
                main = h == 830 and mode == "fixed_mass"
                ax.plot(
                    [float(s["ref"]) for s in r],
                    [float(s["torque"]) for s in r],
                    color=SEA if main else GREY,
                    alpha=1 if main else 0.33,
                    marker="o" if main else "",
                    ms=4,
                    lw=2.3 if main else 1,
                    zorder=4 if main else 2,
                )
        ax.set_xlim(-3.15, 3.45)
        ax.set_xlabel("参考与实测速度相等 · m/s")
    bounds = max(abs(z) for ax in axes for z in ax.get_ylim())
    for ax in axes:
        ax.set_ylim(-bounds, bounds)
    axes[0].set_ylabel("单轮限幅前请求 · N·m")
    fig.text(
        0.045,
        0.043,
        "绿色为 830 mm 固定质量，灰色为其他九种配置。直立、球居中、六帧历史一致。零力矩不代表闭环稳定。",
        color=GREY,
        size=11,
    )
    fig.savefig(out / "trim.png", dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    setup()
    root = Path(__file__).resolve().parents[1] / "reference/rl-v73"
    out = Path(sys.argv[1])
    out.mkdir()
    curves(root, out)
    trim(root, out)
