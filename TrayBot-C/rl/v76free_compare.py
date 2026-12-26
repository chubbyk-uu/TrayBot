"""同场双步长比较。固定 30 场不随结果改变，同时按实际完赛与通过的交集统计。"""
import argparse
import gzip
import json
from pathlib import Path

import numpy as np
from v73_plot import AMBER, GREY, SEA, plt, setup
from v76pure_eval import save
from v76pure_report import read
from v76tray_park import BASE


def check_pair(frozen, joint):
    """核对相同起点、预热数据和全部课程。解冻后允许采样轨迹分化。"""
    a, b = [json.loads((p/"config.json").read_text()) for p in (frozen, joint)]
    assert a.pop("branch") == "frozen" and b.pop("branch") == "joint"
    assert b["lr"].pop("chassis") == a["lr"]["tray"]/5
    np.testing.assert_allclose(b["std"].pop("chassis"), a["wheel_probe"], rtol=1e-6)
    assert a == b and a["stage"] == "3"
    for filename in ("rollout-1.sha256", "rollout-51.sha256", "warmup.tsv"):
        assert (frozen/filename).read_bytes() == (joint/filename).read_bytes(), filename
    with gzip.open(frozen/"course.jsonl.gz") as left, gzip.open(joint/"course.jsonl.gz") as right:
        assert left.read() == right.read()


def compare(mpc, models):
    result, changes = [], []
    # Only a diagnostic reference. The fixed ball never enters free-ball scores.
    fixed_ball = {(r["half"], r["id"]): r for r in read(BASE/"fixture.tsv.gz")
                  if r["group"] == "road"}
    assert len(fixed_ball) == 96
    for half in ("False", "True"):
        def select(rows):
            items = [r for r in rows if r["half"] == half and r.get("arm","ema")=="ema"
                     and r["id"].split("/")[0] in ("M3","slalom","brake","road")]
            idx = {r["id"]: r for r in items}
            assert len(idx) == len(items) == 117
            return idx

        data = {"V2.1":select(mpc), **{name:select(rows) for name, rows in models.items()}}
        flat = [key for key in data["V2.1"] if not key.startswith("road/")]
        road = [key for key in data["V2.1"] if key.startswith("road/")]
        fixed = ["road/"+r["id"] for r in read(BASE/"pairs.tsv.gz")
                 if r["half"]==half and r["shared"]=="True"]
        assert (len(flat),len(road),len(fixed)) == (69,48,30)
        groups = dict(flat=flat, road=road, fixed30=fixed,
            complete=[k for k in road if all(v[k]["end"]=="time" for v in data.values())],
            shared=[k for k in road if all(v[k]["passed"]=="True" for v in data.values())],
            impulse=[k for k in road if k.split("/")[-1] in
                     {"160000009","160000021","160000033","160000045"}])
        assert len(groups["impulse"]) == 4
        for name, items in data.items():
            for k, r in items.items():
                base = data["V2.1"][k]
                assert r["seed"] == base["seed"] and float(r["target"])==float(base["target"])
            for category, keys in groups.items():
                g = [items[k] for k in keys]
                row = dict(half=half, arm=name, group=category, n=len(g),
                    passed=sum(r["passed"]=="True" for r in g),
                    complete=sum(r["end"]=="time" for r in g))
                for field in ("rms", "peak", "speed", "yaw", "stop"):
                    a = [float(r[field]) for r in g if r[field]]
                    row[field+"_n"] = len(a)
                    row[field] = np.mean(a) if a else None
                    if field=="peak":
                        row["worst_peak"] = max(a) if a else None
                result.append(row)
        for key in road:
            r = dict(half=half, id=key, fixed30=key in fixed)
            fixture = fixed_ball[half, key]
            for field in ("fixed_end", "fixed_passed", "fixed_speed", "fixed_yaw", "fixed_stop"):
                r[field] = fixture[field]
            for name, idx in data.items():
                r.update({name+"_"+f:idx[key][f] for f in
                          ("passed","end","seconds","rms","peak","speed","yaw","stop")})
                if "issues" in idx[key]:
                    r[name+"_issues"] = idx[key]["issues"]
            changes.append(r)
    return result, changes


def figure(rows, path):
    setup()
    rows = [r for r in rows if r["half"]=="False"]
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.5))
    fig.subplots_adjust(left=.09, right=.96, bottom=.16, top=.71, wspace=.28)
    fig.text(.035,.89,"自由球同场仿真",fontsize=17,weight="bold")
    fig.text(.035,.79,"D250   /   1 ms   /   末批 EMA   /   不使用探索噪声",color=GREY)
    for ax, (category, field, title, fmt, color) in zip(axes, [
        ("road","passed","道路通过数，满分 48","d",SEA),
        ("fixed30","rms","固定 30 场球距 RMS，mm",".2f",AMBER),
        ("impulse","speed","纵推 4 场速度 MAE，m/s",".3f",GREY)], strict=True):
        g = [r for r in rows if r["group"]==category]
        values = [r[field] for r in g]
        y = np.arange(len(g))
        ax.barh(y,values,color=color,height=.58)
        ax.set_yticks(y,[r["arm"] for r in g] if ax==axes[0] else [""]*len(g))
        ax.invert_yaxis()
        ax.tick_params(length=0)
        ax.set_xlim(0,48 if field=="passed" else max(values)*1.29)
        ax.grid(axis="x", color="#e3e8ec")
        ax.set_title(title,loc="left",fontsize=11)
        for i, value in enumerate(values):
            ax.annotate(format(value, fmt),(value,i),xytext=(5,0),textcoords="offset points",va="center")
    fig.savefig(path, dpi=160)
    plt.close(fig)


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("mpc",type=Path)
    cli.add_argument("out",type=Path)
    cli.add_argument("--branches", nargs=2, metavar=("FROZEN","JOINT"))
    cli.add_argument("model",nargs="+",help="name=archive")
    a = cli.parse_args()
    paths = dict(s.split("=",1) for s in a.model)
    if a.branches:
        check_pair(*(Path(paths[name]) for name in a.branches))
    table, changes = compare(read(a.mpc), {name:read(Path(p)/"scores.tsv.gz") for name,p in paths.items()})
    a.out.mkdir()
    save(a.out/"common.tsv",table)
    save(a.out/"roads.tsv",changes)
    figure(table,a.out/"common.png")
