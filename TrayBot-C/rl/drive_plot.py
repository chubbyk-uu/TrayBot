"""三次横坡险情的左右支撑、横滚和球横移。仿真时间对齐，不调整输入。"""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.ticker import MultipleLocator
import numpy as np
from drive_run import cases
from drive_detail import data
from drive_support import motion


def plot(root, dest, font):
    plt.rcParams.update({"font.family": FontProperties(fname=font).get_name(), "font.size": 11,
                         "axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False})
    fig, ax = plt.subplots(3, 3, figsize=(14, 8.4), sharex="col", sharey="row")
    fig.subplots_adjust(left=.075, right=.975, top=.835, bottom=.135, wspace=.12, hspace=.23)
    fig.text(.06,.94,"横坡上，车轮高差和球的运动并不同步",fontsize=20,weight="bold")
    fig.text(.06,.89,"D250  ·  V2.1  ·  飞智手柄操纵仿真车  ·  1 ms 步长  ·  竖虚线为每局最大球距时刻",
             color="#475569",fontsize=12)
    p = cases()
    for j, (name, title) in enumerate([("standard","标准档   坡肩高差先缩小再放大"),
                                      ("sport1","运动档 1   左右高低互换后碰框"),
                                      ("sport2","运动档 2   平地切入横坡外沿")]):
        i = next(i for i,s in enumerate(p) if s["id"]=="record/"+name)
        d = data(root,f"{i:04d}-mpc21-0-0")
        m = motion(d)
        t = (np.arange(len(d["x"]))+1)/200
        k = np.hypot(d["bx"],d["by"]).argmax()
        target = t[k]
        ax[0,j].set_title(title, pad=10, fontsize=12, weight="bold")
        for h, (key, label, limit, color) in enumerate([("height","左轮下方减右轮下方\n路面高度差 (mm)",135,"#167d78"),
                                                      ("roll","车身横滚 (°)",20,"#435998"),
                                                      ("by","球相对盘心\n横向偏移 (mm)",190,"#bd482e")]):
            a = ax[h,j]
            a.axhline(0,color="#93a4b4",lw=.85)
            a.axvline(target,color="#465462",ls="--",lw=1)
            a.plot(t,m[key],color=color,lw=2)
            a.scatter([target],[m[key][k]],color=color,s=23,zorder=3)
            a.set_xlim(target-2.45,target+.4)
            a.set_ylim(-limit,limit)
            a.xaxis.set_major_locator(MultipleLocator(.5))
            a.grid(axis="x",lw=.35,color="#cbd5e1")
            a.spines[["bottom","left"]].set_color("#cbd5e1")
            if not j:
                a.set_ylabel(label)
            if h==2:
                a.set_xlabel("仿真时间 (s)")
        for z in (-100,100):
            ax[2,j].axhline(z,lw=.65,ls=":",color="#bd482e")
    fig.text(.06,.035,"按车身左右定义正负。横移为正表示球在左侧。点线为横移 ±100 mm，正式评分用二维球距。轮下路面高度不代表轮胎始终接地。",
             fontsize=10,color="#475569")
    fig.savefig(dest, dpi=140, facecolor="white")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("dest", type=Path)
    p.add_argument("--font",default="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    args=p.parse_args()
    plot(args.root,args.dest,args.font)
