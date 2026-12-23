"""Plot archived post-step samples, marking the unmodified M3 scoring window."""

import sys
from pathlib import Path

import numpy as np
from v73_plot import AMBER, GREY, INK, SEA, plt, setup


def plot(old, new, out):
    setup()
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.4), sharex=True, sharey="row")
    fig.subplots_adjust(left=0.095, right=0.962, top=0.79, bottom=0.15, hspace=0.20, wspace=0.11)
    fig.text(0.06, 0.92, "3 m/s 起步   /   速度与球距", size=19, weight="bold")
    fig.text(
        0.06,
        0.85,
        "同一条指令，定线密度立柱。底色标出速度 MAE 的评分窗口（4.5 至 5.8 秒）。",
        size=11,
        color=GREY,
    )
    for col, height in enumerate((630, 1030)):
        axes[0, col].set_title(f"{height} mm", loc="left")
        for ax in axes[:, col]:
            ax.axvspan(4.5, 5.8, color="#e6f0f6")
            ax.grid(axis="y", color="#e4eaeb", lw=0.8)
            ax.set_xlim(2, 6)
            ax.tick_params(length=0, pad=5)
        axes[0, col].axhline(3, ls=":", lw=1.2, c=INK)
        axes[1, col].axhline(100, ls=":", lw=1.2, c=INK)
        axes[1, col].set_xlabel("仿真时间    s")
        for name, folder, color in [("V7.4", old, AMBER), ("V7.5", new, SEA)]:
            (path,) = folder.glob(f"M3_{height}-linear_density_*-0.npz")
            data = np.load(path)["trace"]
            t = np.arange(len(data)) * 0.01 + 0.001
            for ax, k in zip(axes[:, col], (0, 8)):
                ax.plot(t, data[:, k], label=name, c=color, lw=2)
    axes[0, 0].set(ylim=(-0.3, 3.55), ylabel="车速    m/s")
    axes[1, 0].set(ylim=(0, 120), ylabel="球距    mm")
    fig.legend(
        *axes[0, 0].get_legend_handles_labels(),
        loc="upper right",
        bbox_to_anchor=(0.97, 0.967),
        ncol=2,
        frameon=False,
    )
    fig.text(
        0.06,
        0.035,
        "1 ms 仿真，每 10 ms 取一个样本。虚线分别为目标车速与球距峰值上限，正式评分使用完整轨迹。",
        color=GREY,
    )
    fig.savefig(out, dpi=125)
    plt.close(fig)


if __name__ == "__main__":
    plot(*map(Path, sys.argv[1:]))
