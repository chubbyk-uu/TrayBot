"""从冻结轨迹重建冷启动和稳态摆动图。"""

import sys
from pathlib import Path

import numpy as np
from v73_plot import AMBER, GREY, SEA, plt, setup


def plot(root, out):
    setup()
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.9))
    fig.subplots_adjust(
        top=0.80, left=0.087, right=0.965, bottom=0.10, hspace=0.54, wspace=0.25
    )
    fig.text(
        0.06, 0.935, "128 秒冷启动驻车   ·   830 mm 定质量车", size=17, weight="bold"
    )
    fig.text(
        0.06,
        0.872,
        "1 ms 主步长，轨迹每 20 ms 记录一次。末段摆幅减小，低频周期仍在。",
        color=GREY,
    )
    for version, label, color in [
        ("rl-v752/stage2", "V7.5.2", AMBER),
        ("rl-v753", "V7.5.3", SEA),
    ]:
        x = np.load(root / version / "park-0.npz")["trace"]
        t = np.arange(len(x)) / 50
        assert len(x) == 6400
        for ax, y in zip(
            axes.flat,
            [1000 * x[:, 3], x[:, 8], np.rad2deg(x[:, 6]), np.rad2deg(x[:, 7])],
            strict=True,
        ):
            ax.plot(t, y, lw=1.3, color=color, label=label)
    for ax, (title, start, end) in zip(
        axes.flat,
        [
            ("起步前后纵向位置    mm", 0, 12),
            ("球距    mm", 120, 128),
            ("云台俯仰    °", 120, 128),
            ("云台横滚    °", 120, 128),
        ],
        strict=True,
    ):
        ax.set_title(title, loc="left", weight="bold")
        ax.set_xlim(start, end)
        ax.set_xlabel("仿真时间   s")
        ax.grid(axis="y", color="#e7edf3")
    axes[0, 1].set_ylim(bottom=0)
    fig.legend(
        *axes[0, 0].get_legend_handles_labels(),
        loc="upper right",
        ncol=2,
        frameon=False,
        bbox_to_anchor=(0.97, 0.987),
    )
    fig.savefig(out, dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    plot(*map(Path, sys.argv[1:]))
