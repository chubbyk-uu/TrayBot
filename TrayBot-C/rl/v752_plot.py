"""从两组冻结表重建后期关探索曲线，并验证末批与正式评分一致。"""

import sys
from pathlib import Path

from v73_plot import AMBER, GREY, SEA, plt, read, setup


def history(root, arm):
    study = root / ("study" if arm != "old" else "baseline-study")
    park = read(study / "park10.tsv")
    drive = read(study / "driving.tsv")
    points = []
    for p in park:
        if (p["arm"], p["half"], p["height"], p["mode"]) != (
            arm,
            "False",
            "830",
            "fixed_mass",
        ):
            continue
        batch = p["batch"]
        fast = [
            r
            for r in drive
            if r["arm"] == arm and r["batch"] == batch and r["case"].startswith("M3/")
        ]
        assert len(fast) == 10
        if batch == "4883":
            source = {
                "old": root.parent / "rl-v751/stage2",
                "raw": root / "raw",
                "ema": root / "stage2",
            }[arm]
            scores = {
                r["id"]: r for r in read(source / "scores.tsv") if r["half"] == "False"
            }
            for row in fast:
                for k in ("speed", "yaw", "peak", "rms", "passed"):
                    assert row[k] == scores[row["case"]][k]
            ref = read(source / "park.tsv")[0]
            assert p["net"] == ref["net_mm"] and p["pitch"] == ref["pitch_deg"]
        points.append(
            (
                int(batch),
                *(
                    max(float(r[k] or "nan") for r in fast)
                    for k in ("speed", "yaw", "rms")
                ),
                float(p["net"]),
                float(p["pitch"]),
                float(p["roll"]),
            )
        )
    return list(zip(*points, strict=True))


def plot(root, path):
    setup()
    fig, axes = plt.subplots(3, 2, figsize=(11, 8))
    fig.subplots_adjust(
        top=0.825, bottom=0.08, left=0.07, right=0.96, wspace=0.20, hspace=0.52
    )
    fig.text(0.055, 0.945, "后期关探索复测  ·  1 ms", weight="bold", size=18)
    fig.text(
        0.055,
        0.895,
        "高速取十种构型最差值，驻车取 830 mm 定质量车。虚线为门槛，横轴为更新批次。",
        color=GREY,
    )
    panels = [
        ("高速速度 MAE    m/s", 0.10),
        ("高速偏航 MAE    rad/s", 0.10),
        ("高速球距 RMS    mm", 30),
        ("128 秒净位移    mm", 10),
        ("驻车俯仰标准差    °", 0.20),
        ("驻车横滚标准差    °", None),
    ]
    for i, (arm, label, color) in enumerate(
        [
            ("old", "V7.5.1 原始", GREY),
            ("raw", "V7.5.2 原始", AMBER),
            ("ema", "V7.5.2 EMA", SEA),
        ]
    ):
        x, *curves = history(root, arm)
        for ax, (title, limit), series in zip(axes.flat, panels, curves, strict=True):
            if not i:
                ax.grid(axis="y", color="#e7edf3")
                ax.set_title(title, loc="left", weight="bold", size=11)
                if limit:
                    ax.axhline(limit, color="#bf4863", linestyle="--", lw=1)
                ax.set_xticks([3500, 4000, 4500, 4883])
            ax.plot(
                x,
                series,
                marker="osD"[i],
                label=label,
                lw=1.8,
                markersize=4,
                linestyle="-" if i else "none",
                color=color,
            )
    for ax in axes.flat:
        ax.set_ylim(bottom=0)
    fig.legend(
        *axes[0, 0].get_legend_handles_labels(),
        loc="upper right",
        bbox_to_anchor=(0.97, 0.99),
        ncol=3,
        frameon=False,
    )
    fig.savefig(path, dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    plot(*map(Path, sys.argv[1:]))
