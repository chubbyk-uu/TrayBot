"""只读 V7.6 Pure 1a 归档的过程表。"""

import sys
from pathlib import Path

import numpy as np
from v73_plot import AMBER, GREY, INK, SEA, plt, read, setup


def render(source, out):
    setup()
    rows = read(source / "screen.tsv")
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.6))
    fig.subplots_adjust(left=.085, right=.96, top=.80, bottom=.12, wspace=.24, hspace=.42)
    fig.text(.055, .92, "V7.6 Pure   /   固定球底盘训练", fontsize=20, weight="bold")
    fig.text(.055, .865, "D250   ·   1 ms   ·   关闭探索   ·   每 500 批复测一次   ·   浅色区域为课程升速期",
             color=GREY, size=11)
    for ax, (metric, label, threshold) in zip(axes.flat, [
        ("park", "128 秒驻车通过数   /   18", 18),
        ("max_mm", "18 种构型最大净位移   /   mm", 10),
        ("speed", "3 m/s 跟速 MAE   /   m/s", .020),
        ("yaw", "3 m/s 偏航 MAE   /   rad/s", .10),
    ], strict=True):
        ax.set_title(label, loc="left", size=12, pad=10)
        ax.set_xlim(300, 6700)
        ax.axvspan(300, 1500, color="#eef3f7")
        ax.axhline(threshold, color=INK, ls=":", lw=1.25)
        ax.set_xticks([500, 1500, 2500, 3500, 4500, 5500, 6500])
        ax.grid(axis="y", color="#e4e9ed")
        if metric == "park":
            ax.set(ylim=(-1, 19.5), yticks=[0, 3, 6, 9, 12, 15, 18])
        else:
            # Do not plot partial windows or omit an extreme early value.
            ax.set_yscale("log")
            from matplotlib.ticker import FuncFormatter, NullFormatter
            ticks = {
                "max_mm": [2, 5, 10, 20, 50, 100],
                "speed": [0.02, 0.05, 0.1, 0.3, 1, 2],
                "yaw": [0.02, 0.04, 0.1, 0.2, 0.5],
            }
            ax.set_yticks(ticks[metric])
            ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
            ax.yaxis.set_minor_formatter(NullFormatter())
        for arm, color, marker, title in (("raw", AMBER, "s", "原始权重"), ("ema", SEA, "o", "EMA")):
            cases = [r for r in rows if r["arm"] == arm]
            x = [int(r["batch"]) for r in cases]
            y = [float(r[metric]) if r[metric] != "NA" and
                 (metric != "max_mm" or int(r["park_completed"]) == 18) else np.nan for r in cases]
            ax.plot(x, y, color=color, marker=marker, label=title, lw=1.8, ms=5, alpha=.9)
    axes[0,0].legend(loc="lower right", ncol=2, frameon=False)
    fig.text(.055, .037, "横轴为训练批次，虚线为参照值。误差图采用对数刻度，组内有提前终止时留空。高速误差取十车均值，偏航逐车判分。",
             color=GREY, size=10)
    fig.savefig(out, dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    render(Path(sys.argv[1]), Path(sys.argv[2]))
