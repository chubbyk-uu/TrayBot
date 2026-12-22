"""复核最低立柱下的跟速临界场，绘制飞智实录与轮地力。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import matplotlib
import numpy as np
from e6 import check, read, write
from v41_dual import arms, batch, fixtures


def short_mast(z):
    case = next(c for c in fixtures() if c["id"] == "M3/630-linear_density/026")
    original = {v["arm"]: v for v in read(z / "special/full.tsv") if v["id"] == case["id"]}

    def one(job):
        a, h = job
        data, x, _ = batch([case], a, h)
        r = data[0]
        if not h:
            check(abs(float(original[a[0]]["speed_mae"]) - r["speed_mae"]) < 1e-10, a[0])
        np.savez_compressed(
            z / f"m3-026-{a[0]}-{int(h)}.npz",
            trace=x[0, 4000 * (1 + h) : 6200 * (1 + h) : 1 + h].astype("f"),
        )
        return {
            "arm": a[0],
            "half": h,
            "id": case["id"],
            "passed": r["pass"],
            "speed": r["speed_mae"],
            "yaw": r["yaw_mae"],
            "peak": r["ball_peak_mm"],
        }

    with ThreadPoolExecutor(4) as pool:
        rows = list(pool.map(one, [(a, h) for a in arms() for h in [False, True]]))
    write(z / "m3-026.tsv", rows)


def figure(z):
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    plt.rcParams.update(
        {
            "font.sans-serif": ["Noto Sans CJK JP", "DejaVu Sans"],
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.spines.left": False,
            "axes.spines.bottom": False,
            "font.size": 11,
            "text.color": "#263c51",
        }
    )
    fig, (top, bot) = plt.subplots(
        2, 1, figsize=(10, 5.8), sharex=True, gridspec_kw={"height_ratios": [1.6, 1]}
    )
    t = 29 + np.arange(1, 3001) * 0.001
    for a, label, color in [
        ("mpc21", "V2.1", "#205879"),
        ("P1-quiet", "PPO quiet", "#008579"),
        ("D1-quiet", "DAgger quiet", "#c64b24"),
    ]:
        with np.load(z / "corner" / f"{a}-1-arena.npz") as f:
            x = f["trace"]
        top.plot(t, 1000 * np.linalg.norm(x[:, 2:4], axis=1), c=color, label=label, lw=1.8)
    top.axhline(100, ls="--", lw=1, color="#798798")
    top.text(29.85, 103, "100 mm 评分线", fontsize=10)
    top.set_ylim(0, 115)
    top.set_ylabel("球距 (mm)")
    top.legend(loc="upper left", ncol=3, bbox_to_anchor=(0, 1.21), frameon=False)
    for j, (label, color) in enumerate([("左轮", "#c64b24"), ("右轮", "#205879")]):
        bot.plot(t, x[:, 33 + j], label=label, c=color, lw=1, alpha=0.87)
    bot.set_ylabel("法向力 (N)")
    bot.legend(ncol=2, loc="upper right", frameon=False)
    bot.set_xlabel("仿真时间 (s)")
    bot.set_xlim(29.8, 31)
    for ax in (top, bot):
        ax.axvspan(30.3575, 30.3895, color="#c64b24", alpha=0.15, lw=0)
        ax.grid(axis="y", alpha=0.2)
    fig.suptitle(
        "飞智实录经过混合坡顶    /    0.5 ms 步长", fontweight="bold", x=0.095, ha="left", fontsize=15
    )
    fig.text(
        0.095, 0.018, "下图为 DAgger quiet。色带标出峰值附近左轮连续 32 ms 无接触的时段。", fontsize=10
    )
    fig.subplots_adjust(left=0.10, right=0.97, bottom=0.16, top=0.81, hspace=0.15)
    fig.savefig(z / "corner.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    figure(root)
    short_mast(root)
