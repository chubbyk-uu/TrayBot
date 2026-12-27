"""用初筛表重画开发集时间线。"""

import csv
import gzip
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager


def read(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def draw(root, out):
    rows = read(root / "summary.tsv.gz")
    chosen = [int(x["center"]) for x in read(root / "candidates.tsv")]

    def series(name):
        return np.array([float(r[name]) for r in rows])

    steps = series("batch")
    ink, teal, blue, red = "#172b40", "#057568", "#205baa", "#b94126"
    plt.rcParams.update(
        {
            "font.size": 11,
            "text.color": ink,
            "axes.labelcolor": ink,
            "xtick.color": ink,
            "ytick.color": ink,
            "axes.unicode_minus": False,
        }
    )
    installed = {f.name for f in font_manager.fontManager.ttflist}
    for font in ("Noto Sans CJK SC", "Noto Sans CJK JP", "Microsoft YaHei", "SimHei"):
        if font in installed:
            plt.rcParams["font.family"] = font
            break
    fig, ax = plt.subplots(4, 1, figsize=(12, 8.8), sharex=True, dpi=150)
    fig.subplots_adjust(left=0.068, right=0.968, top=0.85, bottom=0.10, hspace=0.60)
    fig.text(0.034, 0.953, "同一次 SAC 训练的 96 个检查点", size=18, weight="bold")
    fig.text(
        0.034,
        0.912,
        "V8-2R  /  D250  /  固定球  /  1 ms　　绿色竖线为复测候选，灰色虚线为与 PPO 等耗时的第 6,650 批",
        color="#425769",
    )

    def plot(i, title, lines, ticks=None):
        a = ax[i]
        a.spines[:].set_visible(False)
        a.grid(axis="y", color="#e1e7eb", linewidth=0.85)
        a.set_axisbelow(True)
        a.tick_params(axis="both", length=0, pad=6)
        a.set_title(title, loc="left", pad=10, fontsize=12, weight="bold")
        a.axvline(6650, color="#526575", lw=1.1, ls="--", zorder=1)
        for step in chosen:
            a.axvline(step, color="#2b9d72", lw=2.1, alpha=0.65, zorder=1)
        for name, label, color in lines:
            a.plot(steps, series(name), color=color, lw=1.7, marker=".", ms=3, label=label)
        if ticks is not None:
            a.set_yticks(ticks)
        a.legend(loc="lower right", ncol=3, frameon=False, bbox_to_anchor=(1, 1), borderaxespad=0)
        a.set_xlim(4980, 9770)
        a.margins(y=0.14)

    plot(0, "开发道路（48 场）", [("road", "通过", blue), ("complete", "完赛", teal)])
    plot(1, "平地驻车 128 秒（18 辆）", [("park", "通过", blue)], [0, 6, 12, 18])
    plot(
        2,
        "12° 上坡停车（20 场）",
        [
            ("uphill_complete", "完赛", teal),
            ("uphill_locked", "完赛且锁存", blue),
            ("uphill_alerts", "25 Hz 告警", red),
        ],
        [0, 5, 10, 15, 20],
    )
    plot(
        3,
        "12° 上坡停车位移（mm，对数刻度）",
        [("uphill_p90_mm", "完赛车 P90", red), ("uphill_median_mm", "完赛车中位数", blue)],
    )
    ax[-1].set_yscale("log")
    ax[-1].set_yticks([100, 300, 1000, 3000, 10000], labels=["100", "300", "1000", "3000", "10000"])
    ax[-1].minorticks_off()
    ax[-1].set_xticks([*range(5000, 9501, 500), 9750])
    fig.text(
        0.051,
        0.021,
        "横轴为训练批号。位移取第 16 到 40 秒的净位移，提前终止的车不参加位移统计。",
        color="#425769",
        size=10.5,
    )
    fig.savefig(out)
    plt.close(fig)


if __name__ == "__main__":
    draw(Path(sys.argv[1]), sys.argv[2])
