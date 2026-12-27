"""从归档的内环拍重画三类横滚失分时序。"""

import argparse
from pathlib import Path

import numpy as np
from v8_archive import read


def graph(samples, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    from matplotlib.ticker import MaxNLocator

    font = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    blue, red, dark, gray = "#007b83", "#c54a20", "#162f47", "#61768a"
    charts = [
        (153,45.8,47.2,"标准档实录　关节接近行程上限",46.600),
        (155,52.9,53.515,"运动档实录 1　回正时球横穿盘心",53.264),
        (560,4.35,5.25,"连续换坡　离开后球仍在外滚",4.802),
    ]
    fig, axes = plt.subplots(4,3,figsize=(13,8.2),sharex="col")
    fig.subplots_adjust(left=.086,right=.974,top=.825,bottom=.09,wspace=.21,hspace=.25)
    fig.text(.05,.946,"同一套 V2.1，三种横滚险情",fontproperties=font,fontsize=18,color=dark)
    fig.text(.05,.9,"D250 自由球仿真   /   1 ms 积分，2 ms 记录   /   时间单位为秒，各列横轴范围不同",
             fontproperties=font,fontsize=10,color=gray)
    rows = read(samples)
    specs = [
        [("roll",dark,"车身")],
        [("world_r",red,"盘面目标"),("plan_wr",blue,"受限参考"),("wr",dark,"实际盘面")],
        [("tau_roll",dark,"横滚力矩")],
        [("by",dark,"横向球位")],
    ]
    for col,(case,lo,hi,title,mark) in enumerate(charts):
        r = [v for v in rows if v["name"]==f"main-{case:04d}-mpc21-0-0"
             and lo*1000 <= int(v["t_ms"]) <= hi*1000]
        t = np.array([int(v["t_ms"]) for v in r])*.001
        axes[0,col].set_title(title,fontproperties=font,fontsize=12,pad=12,color=dark)
        for j,series in enumerate(specs):
            ax = axes[j,col]
            ax.set_xlim(lo,hi)
            ax.set_facecolor("#f6f8fb")
            ax.axhline(0,color="#bdcad5",lw=1)
            ax.axvline(mark,color=gray,ls=":",lw=1.2)
            ax.xaxis.set_major_locator(MaxNLocator(5))
            ax.tick_params(labelsize=9,length=0,pad=4,colors=gray)
            ax.spines[:].set_visible(False)
            if col==0:
                ax.set_ylabel(("车身横滚 °","盘面横滚 °","横滚力矩 N·m","横向球位 mm")[j],
                              fontproperties=font,fontsize=10,color=dark)
            if j==2:
                ax.set_ylim(-4.2,4.2)
                ax.set_yticks([-4,0,4])
            if j==3:
                ax.set_ylim(-200,200)
                ax.set_yticks([-100,0,100])
                for y in (-100,100):
                    ax.axhline(y,color=red,lw=.9,ls="--")
            for key,color,label in series:
                y = np.array([float(v[key]) for v in r])
                ax.plot(t,y*(180/np.pi if j<=1 else (1000 if j==3 else 1)),color=color,
                        lw=1.7,label=label)
    fig.legend(*axes[1,0].get_legend_handles_labels(),ncol=3,frameon=False,
               loc="upper right",bbox_to_anchor=(.96,.96),prop=font)
    fig.text(.05,.023,"竖线依次标记 46.600 s、横向球位过零、车轴驶出末段。横虚线是 ±100 mm，正式评分按二维球距。",
             color=gray,fontproperties=font,fontsize=10)
    fig.savefig(out,dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    root = p.parse_args().folder
    graph(root/"samples.tsv.gz",root/"roll.png")
