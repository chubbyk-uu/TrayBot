"""Plot paired steering traces and deterministic development checks from frozen artifacts."""

import sys
from pathlib import Path

import numpy as np
from v73_plot import AMBER, GREY, INK, SEA, plt, read, setup


def plot(old, new, out):
    setup()
    fig, axes = plt.subplots(3, 2, figsize=(12, 8), gridspec_kw={"width_ratios": [1.65, 1]})
    fig.subplots_adjust(left=0.07, right=0.967, top=0.806, bottom=0.135, hspace=0.47, wspace=0.2)
    fig.text(0.04, 0.938, "V7.4   /   高速转向与驻车", size=21, weight="bold")
    fig.text(0.07, 0.878, "同一场 3 m/s 转向    ·    830 mm，固定质量，1 ms", size=12)
    fig.text(0.656, 0.878, "第二阶段    ·    关探索复测", size=12)
    for ax in axes.flat:
        ax.grid(axis="y", color="#e5ebed")
        ax.tick_params(length=0, pad=5)
    for ax, title in zip(axes[:, 0], ("车速   m/s", "偏航角速度   rad/s", "球距   mm")):
        ax.set_title(title, loc="left")
        ax.set(xticks=range(0, 17, 2), xlim=(0, 16))
    for ax, title in zip(
        axes[:, 1], ("开发驾驶通过数   / 20", "128 秒净位移   mm", "末 24 秒俯仰标准差   °")
    ):
        ax.set_title(title, loc="left")
        ax.set(xticks=range(0, 31, 6), xlim=(-0.6, 30.6))
    axes[0, 0].axvspan(4.5, 5.8, color="#e0f3ef")
    axes[1, 0].axvspan(7, 8.5, color="#e0f3ef")
    axes[0, 1].set(ylim=(-1, 21), yticks=range(0, 21, 5))
    for ax, limit in [(axes[2, 0], 100), (axes[1, 1], 10), (axes[2, 1], 0.2)]:
        ax.axhline(limit, color=GREY, lw=1, ls=":")
        ax.set_ylim(bottom=0, auto=True)
    traces = []
    for version, folder, color in (("V7.3", old, AMBER), ("V7.4", new, SEA)):
        trace = np.load(folder / "M3_830-fixed_mass_095-0.npz")["trace"]
        traces.append(trace)
        time = 0.001 + 0.01 * np.arange(len(trace))
        for ax, col in zip(axes[:, 0], (0, 1, 8)):
            ax.plot(time, trace[:, col], c=color, lw=1.7, label=version)
            if time[-1] < 15.98:
                ax.scatter(time[-1], trace[-1, col], color=color, marker="x", zorder=5)
        rows = read(folder / "screen.tsv")
        steps = np.array([int(r["batch"]) for r in rows]) * 6144 / 1e6
        for ax, key in zip(axes[:, 1], ("passed", "net_mm", "pitch")):
            value = [
                float(r[key]) if key == "passed" or float(r["park_s"]) == 128 else np.nan
                for r in rows
            ]
            ax.plot(steps, value, color=color, lw=1.6, marker="o", ms=4)
    n = min(map(len, traces))
    np.testing.assert_array_equal(traces[0][:n, 9:11], traces[1][:n, 9:11])
    longer = max(traces, key=len)
    for ax, col in zip(axes[:2, 0], (9, 10)):
        ax.step(
            0.001 + 0.01 * np.arange(len(longer)),
            longer[:, col],
            where="post",
            c=INK,
            lw=1.2,
            ls="--",
            label="原指令",
        )
    axes[2, 0].set_xlabel("仿真时间   s")
    axes[2, 1].set_xlabel("训练步数   百万步")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles, labels, loc="upper right", bbox_to_anchor=(0.972, 0.987), ncol=3, frameon=False
    )
    fig.text(
        0.07,
        0.033,
        "浅绿区域为评分窗口，× 表示提前终止。点线标出球距峰值、净位移和俯仰门槛。开发驾驶与正式验收分开计分。",
        color=GREY,
    )
    fig.savefig(out, dpi=135)
    plt.close(fig)


if __name__ == "__main__":
    plot(*map(Path, sys.argv[1:]))
