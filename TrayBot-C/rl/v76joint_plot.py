"""用已归档的独立评测表重画联合训练曲线。"""
import sys
from pathlib import Path
import numpy as np
from v73_plot import AMBER, SEA, GREY, INK, plt, read, setup


def plot(root, path):
    setup()
    fig, axes = plt.subplots(3, 2, figsize=(12, 10))
    fig.subplots_adjust(top=.855, left=.075, right=.97, bottom=.095, hspace=.54, wspace=.21)
    fig.text(.055, .933, "平地和道路一起练，哪些指标能同时守住？", fontsize=20, weight="bold")
    fig.text(.055, .892, "V7.6    /    D250 固定球    /    1 ms 开发复测    /    各检查点 EMA，关闭探索",
             size=11, color=GREY)
    scores = read(root/"road-screen.tsv")
    records = read(root/"response.tsv")
    base = read(root/"response-1a.tsv")
    level = [r for r in scores if r["profile"] == "level"]
    batches = [int(r["batch"]) for r in level]
    x = np.array(batches) * 6144 / 1e6
    titles = ["道路通过数  /  48", "道路完赛数  /  48", "18 种构型最大驻车净位移  /  mm",
              "3 m/s 十车速度 MAE  /  m/s", "入坡后 1.2～1.6 秒速度 MAE  /  m/s",
              "单轮失载后 400 ms 偏航率积分绝对值  /  rad"]
    for i, (ax, title) in enumerate(zip(axes.flat, titles)):
        ax.set_title(title, loc="left", fontsize=12, pad=10, weight="bold")
        ax.grid(axis="y", color="#d7dfe3", linewidth=.6)
        ax.set_xlim(0, 61)
        if i > 3:
            ax.set_xlabel("训练决策步  /  百万")
        if i < 4:
            for label, color in (("level", SEA), ("follow", AMBER)):
                if i >= 2 and label == "follow":
                    continue
                key = ("passed", "complete", "max_mm", "speed")[i]
                ys = [float(s[key] or "nan") for s in scores if s["profile"] == label]
                ax.plot(x, ys, marker="o", markersize=4, color=color, linewidth=1.8)
            ax.axhline((31, 40, 10, .02)[i], ls="--", lw=1.2, color=GREY)
            if i in (2, 3):
                ax.set_ylim(bottom=0)
        else:
            key = "speed2" if i == 4 else "heading400"
            cases = (6, 11, 18, 35, 47) if i == 4 else (5, 15, 17)
            def mean(rows):
                v = [float(r[key]) for r in rows if int(r["seed"])-160000000 in cases and r[key]]
                return np.mean(v) if len(v) == len(cases) else np.nan
            ax.plot(x, [mean([r for r in records if r["batch"] == str(b)]) for b in batches],
                    marker="o", markersize=4, color=SEA, linewidth=1.8)
            ax.axhline(mean(base), color=GREY, lw=1.2, ls=":")
            ax.set_ylim(bottom=0)
    fig.legend(handles=[plt.Line2D([0], [0], color=c, lw=2, label=label)
                        for c, label in ((SEA, "水平盘"), (AMBER, "随动盘"))],
               loc="upper right", bbox_to_anchor=(.965, .96), frameon=False, ncol=2)
    fig.text(.055, .02, "虚线为放行线。底排点线为 1a，左图取原失分的五条坡路，右图取三条单轮锐边路。缺少完整事件窗时留空。",
             fontsize=10, color=GREY)
    fig.savefig(path, dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    plot(Path(sys.argv[1]), sys.argv[2])
