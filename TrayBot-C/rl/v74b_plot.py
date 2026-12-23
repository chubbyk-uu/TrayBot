"""Rebuild paired 3 m/s results and the guardrails from the two frozen tables."""

import json
import sys
from pathlib import Path

import numpy as np
from v73_plot import AMBER, GREY, INK, SEA, plt, read, setup


def fast(root):
    return [
        r
        for r in read(root / "scores.tsv")
        if r["half"] == "False" and r["group"] == "M3" and float(r["target"]) == 3
    ]


def plot(old, new, out):
    setup()
    cfg = json.loads((new / "config.json").read_text())
    label = "V7.4-B"
    if cfg["version"] == "7.5":
        label = "V7.5" if cfg["wide"] else "V7.5 原奖励"
    old_rows, new_rows = fast(old), fast(new)
    names = [x["id"] for x in old_rows]
    assert len(names) == 10 and names == [x["id"] for x in new_rows]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8.6), gridspec_kw={"height_ratios": [1.42, 1]})
    fig.subplots_adjust(left=0.117, right=0.967, top=0.823, bottom=0.136, hspace=0.45, wspace=0.28)
    fig.text(0.055, 0.941, f"{label}   /   3 m/s 高速稳球与驻车", size=20, weight="bold")
    fig.text(
        0.055,
        0.885,
        "上图为末批 M3 全部十种构型，1 ms 步长。下图为第二阶段关探索复测。",
        color=GREY,
        size=11,
    )
    y = np.arange(10)
    labels = [
        k.split("/")[1].split("-")[0] + ("   定质量" if "fixed" in k else "   定线密度")
        for k in names
    ]
    for ax, key, title, lim in zip(
        axes[0], ["rms", "peak"], ["球距 RMS    mm", "球距峰值    mm"], [30, 100]
    ):
        ax.set_title(title, loc="left")
        ax.axvline(lim, c=INK, ls=":", lw=1.4)
        a, b = [[float(r[key]) for r in rows] for rows in (old_rows, new_rows)]
        ax.set(
            yticks=y,
            yticklabels=labels if key == "rms" else [],
            ylim=(9.6, -0.6),
            xlim=(0, max(lim, *a, *b) * 1.19),
        )
        ax.grid(axis="x", color="#e4eaeb")
        ax.hlines(y, a, b, color="#a9bcc5", lw=2)
        ax.scatter(a, y, marker="s", s=33, c=AMBER, label="V7.4", zorder=3)
        ax.scatter(b, y, s=43, c=SEA, label=label, zorder=4)
        for i, v in enumerate(b):
            ax.text(
                max(v, a[i]) + ax.get_xlim()[1] * 0.025,
                i,
                f"{v:.1f}",
                va="center",
                bbox={"facecolor": "white", "edgecolor": "none", "pad": 0.6},
                size=9,
                color=SEA,
            )
    for ax, key, title, lim in zip(
        axes[1],
        ["passed", "net_mm"],
        ["开发驾驶通过数    / 20", "128 秒驻车净位移    mm"],
        [20, 10],
    ):
        ax.set_title(title, loc="left")
        ax.grid(axis="y", color="#e4eaeb")
        ax.axhline(lim, c=INK, ls=":", lw=1.4)
        for folder, color in [(old, AMBER), (new, SEA)]:
            data = read(folder / "screen.tsv")
            t = [int(r["batch"]) * 6144 / 1e6 for r in data]
            vals = [
                float(r[key]) if key == "passed" or float(r["park_s"]) == 128 else np.nan
                for r in data
            ]
            ax.plot(t, vals, c=color, marker="o", ms=4, lw=1.7)
        ax.set(
            xticks=np.arange(3, 31, 3),
            xlabel="训练步数    百万步",
            ylim=(0, 21 if key == "passed" else None),
        )
    for ax in axes.flat:
        ax.tick_params(length=0, pad=6)
    handles, tags = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles, tags, loc="upper right", bbox_to_anchor=(0.977, 0.977), ncol=2, frameon=False
    )
    fig.text(
        0.055,
        0.035,
        f"构型按高度（mm）和立柱质量模式排列，数字为 {label} 实测值。点线标出各项要求，原评分窗口不变。",
        color=GREY,
    )
    fig.savefig(out, dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    plot(*map(Path, sys.argv[1:]))
