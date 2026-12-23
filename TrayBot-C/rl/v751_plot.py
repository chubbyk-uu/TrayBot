"""Compare the two frozen training histories. The last evaluation stays the formal score."""

import sys
from pathlib import Path

import numpy as np
from e6 import check, read, write
from v73_plot import AMBER, GREY, INK, SEA, plt, setup


def history(folder, checks, label):
    table = []
    for step in read(folder / "screen.tsv"):
        batch = int(step["batch"])
        rows = read(checks / f"monitor-{batch}.tsv")
        fast = [r for r in rows if r["case"].startswith("M3/")]
        long = [r for r in rows if r["case"].startswith("long-")]
        check(len(fast) == 10 and len(long) == 2, step)
        check(all(int(r["batch"]) == batch for r in rows), step)
        if batch == 4883:
            scores = {r["id"]: r for r in read(folder / "scores.tsv") if r["half"] == "False"}
            manual = {r["case"]: r for r in read(folder / "manual.tsv") if r["half"] == "False"}
            for r in rows:
                key = r["case"]
                ref = manual[key] if key in manual else scores[key]
                for k in ("speed", "yaw", "peak", "end", "passed"):
                    check(r[k] == ref[k], (key, k))

        def worst(group, key):
            if all(r[key] for r in group):
                return max(float(r[key]) for r in group)

        table.append(
            dict(
                arm=label,
                batch=batch,
                dev=step["passed"],
                stand=step["stand"],
                fast=sum(r["passed"] == "True" for r in fast),
                complete=sum(r["end"] == "time" for r in fast),
                speed=worst(fast, "speed"),
                yaw=worst(fast, "yaw"),
                peak=worst(fast, "peak"),
                rms=worst(fast, "rms"),
                turn_peak=worst(fast, "turn_peak")
                if all(float(r["turn_s"]) == 3 for r in fast)
                else None,
                long_speed=worst(long, "speed") if all(r["end"] == "time" for r in long) else None,
                long_pass=sum(r["passed"] == "True" for r in long),
                net_mm=step["net_mm"] if float(step["park_s"]) == 128 else None,
                pitch=step["pitch"] if float(step["park_s"]) == 128 else None,
                roll=step["roll"] if float(step["park_s"]) == 128 else None,
            )
        )
    return table


def plot(old, root, out):
    setup()
    rows = [
        history(old, root / "baseline", "V7.5"),
        history(root / "stage2", root / "stage2", "V7.5.1"),
    ]
    write(out / "progress.tsv", rows[0] + rows[1])
    fig, axes = plt.subplots(4, 2, figsize=(12, 11))
    fig.subplots_adjust(left=0.085, right=0.965, bottom=0.102, top=0.865, wspace=0.21, hspace=0.61)
    fig.text(0.055, 0.94, "高速跟踪、稳球与驻车", size=20, weight="bold")
    fig.text(
        0.055,
        0.895,
        "同一份第一阶段模型，关探索复测。前五项取 3 m/s 十种构型，误差和峰值取当批最差值。",
        color=GREY,
        size=11,
    )
    for ax, (key, title, limit) in zip(
        axes.flat,
        [
            ("fast", "高速通过数    / 10", 10),
            ("speed", "速度 MAE    m/s", 0.10),
            ("yaw", "偏航 MAE    rad/s", 0.10),
            ("rms", "球距 RMS    mm", 30),
            ("turn_peak", "入弯 6～9 秒球距峰值    mm", 100),
            ("long_speed", "标准档两条长驾驶最差速度 MAE    m/s", 0.10),
            ("net_mm", "128 秒驻车净位移    mm", 10),
            ("pitch", "末 24 秒俯仰标准差    °", 0.20),
        ],
        strict=True,
    ):
        ax.set_title(title, loc="left", size=12)
        ax.axhline(limit, color=INK, lw=1.25, ls=":")
        for series, c in zip(rows, (AMBER, SEA)):
            y = [float(r[key]) if r[key] is not None else np.nan for r in series]
            ax.plot(
                [r["batch"] * 6144 / 1e6 for r in series],
                y,
                c=c,
                marker="o",
                ms=4,
                lw=1.65,
                label=series[0]["arm"],
            )
        ax.set(xticks=np.arange(3, 31, 3), ylim=(-0.4 if key == "fast" else 0, None))
        ax.tick_params(length=0, pad=5)
        ax.grid(axis="y", color="#dfe6eb")
    fig.legend(
        *axes[0, 0].get_legend_handles_labels(),
        loc="upper right",
        bbox_to_anchor=(0.98, 0.97),
        ncol=2,
        frameon=False,
    )
    fig.text(
        0.055,
        0.032,
        "横轴为第二阶段训练步数（百万步）。点线为验收参考，缺少完整入弯、长驾驶或驻车窗口时留空。",
        color=GREY,
    )
    fig.savefig(out / "progress.png", dpi=125)
    plt.close(fig)


if __name__ == "__main__":
    plot(*map(Path, sys.argv[1:]))
