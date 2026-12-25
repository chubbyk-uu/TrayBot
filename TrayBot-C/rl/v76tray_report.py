"""校验 2a 的冻结模型、训练样本和末批成绩，保留三种同底盘对照。"""
import gzip
import hashlib
import json
import shutil
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from v73_plot import AMBER, GREY, SEA, plt, setup
from v76pure_course import plan
from v76pure_eval import save
from v76pure_report import read
from v76pure_road_report import pack
from v76tray import FROZEN, SHA, frozen_chassis

STEPS = 3200
CHECKS = [100, 250, *range(500, 3200, 500), STEPS]


def verify(root, out):
    cfg = json.loads((root/"config.json").read_text())
    frozen_chassis()
    assert cfg["sha256"] == SHA and cfg["seed"] == 1662000000
    assert (cfg["stream"], cfg["stage"], cfg["steps"]) == (0, "2a", STEPS)
    updates = read(root/"updates.tsv")
    assert len(updates) == STEPS
    for i, row in enumerate(updates, 1):
        assert int(row["batch"]) == i and int(row["all_n"]) == 6144
        assert float(row["common"]) == float(row["diff"]) == 0
        assert float(row["tray_ratio_error"]) <= 2e-4
        assert all(0 <= float(row[k]) <= .010001 for k in row if k.endswith("_kl") and row[k])
    summaries = []
    with gzip.open(root/"course.jsonl.gz", "rt") as f:
        course = [json.loads(line) for line in f]
    assert len(course) == 64
    for bank, b in enumerate(course):
        assert b == dict(bank=bank, level=min(1., bank/15), specs=plan("2a", bank, min(1., bank/15)))
        rows = read(root/f"episodes-{bank:03d}.tsv.gz")
        values = read(root/f"values-{bank:03d}.tsv")
        for group, n in Counter(s["group"] for s in b["specs"]).items():
            g = [r for r in rows if r["group"] == group]
            v = [r for r in values if r["group"] == group]
            assert sum(int(r["steps"]) for r in g) == sum(int(r["n"]) for r in v) == n*6400
            failures = sum(r["end"] not in ("bank", "time") for r in g)
            assert sum(int(r["failures"]) for r in v) == failures
            summaries.append(dict(
                bank=bank, group=group, lanes=n, steps=n*6400, attempts=len(g),
                time=sum(r["end"] == "time" for r in g), failures=failures,
                rim=sum(r["end"] == "rim" for r in g),
                hold128=sum(bool(r["mm128"]) for r in g),
                **{k: sum(int(r[k]) for r in g) for k in (
                    "fast", "full_turn", "fast_brake", "restart", "pushed",
                    "park_steps", "missing", "reacquire")},
                critic_bias=sum(float(r["err"]) for r in v)/(n*6400),
                critic_rmse=np.sqrt(sum(float(r["err2"]) for r in v)/(n*6400))))
    assert sum(r["failures"] for r in summaries) == sum(int(r["failures"]) for r in updates)
    save(out/"coverage.tsv", summaries)
    detail = []
    for batch in CHECKS:
        rows = read(root/f"batch-{batch:04d}"/"starts.tsv")
        assert len(rows) == (480 if batch in (100, 250, 500, STEPS) else 240)
        detail.extend(dict(batch=batch, **r) for r in rows)
    save(out/"starts.tsv", detail)
    print("steps", len(updates)*6144, "failures", sum(r["failures"] for r in summaries),
          "ratio", max(float(r["tray_ratio_error"]) for r in updates),
          "rejections", sum(int(r["tray_rejected"]) for r in updates))


def paired(rows):
    fixed = [r for r in read(FROZEN.parent/"flat-scores.tsv.gz")
             if r["arm"] == "ema" and r["profile"] == "level"]
    fixed += [dict(r, id="road/"+r["id"]) for r in read(FROZEN.parent/"joint-scores.tsv.gz")
              if r["profile"] == "level" and r["id"].count("/") == 1]
    groups = {arm: {(r["half"], r["id"]): r for r in rows if r["arm"] == arm}
              for arm in ("level", "ema")}
    result = []
    for a in fixed:
        key = (a["half"], a["id"])
        b, c = [g[key] for g in groups.values()]
        assert a["seed"] == b["seed"] == c["seed"]
        row = dict(half=a["half"], group=c["group"], id=a["id"])
        for tag, s in (("fixed", a), ("level", b), ("ema", c)):
            for k in ("passed", "end", "seconds", "speed", "yaw", "stop", "net_mm", "rms", "peak"):
                row[tag+"_"+k] = s.get(k)
        result.append(row)
    assert len(result) == (121 + 48)*2
    return result


def progress(d, results):
    rows = []
    for n in [250, *range(500, 3200, 500), STEPS]:
        file = d/f"q-{n}"/"scores.tsv"
        part = read(file) if n != STEPS else results
        r = [s for s in part if s["arm"] == "ema" and s["half"] == "False"]
        p = next(s for s in r if s["id"] == "park/830-fixed_mass")
        g = [s for s in r if s["group"] in ("M3", "brake", "slalom")]
        assert len(g) == 69
        rows.append(dict(batch=n, passed=sum(s["passed"] == "True" for s in g),
                         complete=sum(s["end"] == "time" for s in g),
                         rim=sum(s["end"] == "rim" for s in g),
                         net_mm=p["net_mm"], pitch=p["pitch"], roll=p["roll"],
                         park=p["passed"], end=p["end"]))
    return rows


def plot(out):
    setup()
    starts = [r for r in read(out/"screen.tsv") if float(r["level"]) == 1.]
    motion = read(out/"progress.tsv")
    fig, axes = plt.subplots(2, 2, figsize=(11.6, 7))
    fig.subplots_adjust(left=.08, right=.96, bottom=.11, top=.762, wspace=.22, hspace=.46)
    fig.text(.05, .92, "冻结底盘后，托盘学会了什么？", fontsize=19, weight="bold")
    fig.text(.05, .852, "D250  ·  自由球  ·  1 ms  ·  关闭探索  ·  未挑选中间权重", color=GREY)

    def panel(ax, data, title, series, threshold=None):
        ax.set_title(title, loc="left", pad=10, weight="bold")
        for color, (key, label) in zip((SEA, AMBER), series):
            ax.plot([int(r["batch"]) for r in data], [float(r[key] or "nan") for r in data],
                    "-o", color=color, label=label, ms=4)
        if threshold:
            ax.axhline(threshold, color=GREY, ls="--", lw=1)
        ax.set_ylim(bottom=0)
        ax.set_xlim(0, 3300)
        ax.set_xticks(range(0, 3201, 800))
        ax.grid(axis="y", color="#dce4e7")
        ax.tick_params(length=0)
        ax.legend(loc="best", frameon=False, fontsize=9)

    panel(axes[0, 0], starts, "满难度首发  /  240 次", [("reached_16", "到达 16 秒"), ("rim", "碰框")])
    panel(axes[0, 1], motion, "平地动作  /  69 场", [("passed", "通过"), ("complete", "完赛")], 69)
    panel(axes[1, 0], starts, "满难度首发球距均值  /  mm", [("mean_rms_mm", "RMS"), ("mean_peak_mm", "峰值")])
    panel(axes[1, 1], motion, "末 24 秒云台角度标准差  /  °", [("pitch", "俯仰"), ("roll", "横滚")], .2)
    fig.text(.5, .036, "训练批次    ·    虚线为平地通过要求和驻车俯仰上限", ha="center", color=GREY)
    fig.savefig(out/"curves.png", dpi=145)
    plt.close(fig)


def report(d, out):
    out.mkdir()
    root = d/"train"
    verify(root, out)
    for f in ("config.json", "initial.npy", "elapsed.txt", "first-failure.npz", "screen.tsv", "course.jsonl.gz"):
        shutil.copyfile(root/f, out/f)
    for f in ("raw.npy", "ema.npy"):
        shutil.copyfile(root/f"batch-{STEPS}"/f, out/f)
    pack(root/"updates.tsv", out/"updates.tsv.gz")
    results = read(d/"final/scores.tsv")
    assert len(results) == 193*6
    save(out/"fixture.tsv", paired(results))
    save(out/"progress.tsv", progress(d, results))
    shutil.copyfile(d/"final/summary.tsv", out/"summary.tsv")
    pack(d/"final/scores.tsv", out/"scores.tsv.gz")
    for path in (d/"pairs").glob("*.tsv"):
        shutil.copyfile(path, out/path.name)
    assert len(read(out/"pairs.tsv")) == 96
    idle = read(d/"idle.tsv")
    for r in idle:
        if r["until"] == "128" and r["arm"] in ("3200", "ema", "raw"):
            tag = "ema" if r["arm"] == "3200" else r["arm"]
            main = next(s for s in results if s["arm"] == tag and s["half"] == r["half"]
                        and s["id"] == "park/830-fixed_mass")
            for k in ("net_mm", "pitch", "roll"):
                assert abs(float(main[k]) - float(r[k])) < 1.e-9
    response = read(d/"sensitivity.tsv")
    for r in response:
        expected = next(s for s in idle if s["until"] == "128" and s["half"] == r["half"]
                        and s["arm"] == ("ema" if r["half"] == "True" else r["batch"]))
        for axis in ("pitch", "roll"):
            assert abs(float(expected[axis]) - float(r[axis])) < 1e-6
    shutil.copyfile(d/"idle.tsv", out/"idle.tsv")
    shutil.copyfile(d/"sensitivity.tsv", out/"sensitivity.tsv")
    for name in ("fixture", "pairs", "matched", "starts", "idle"):
        pack(out/(name+".tsv"), out/(name+".tsv.gz"))
        (out/(name+".tsv")).unlink()
    # Keep compact post-integration traces. The exact same terminal window is reproducible.
    for src in sorted((d/"final").glob("0-*.npz")):
        if src.name.startswith(("0-M3_", "0-park_830-fixed_mass", "0-manual_pad", "0-stand_")):
            shutil.copyfile(src, out/src.name)
    plot(out)
    if "tray_park_scale" in json.loads((root/"config.json").read_text()):
        import v76tray_park
        v76tray_park.report(d, out)
    with (out/"SHA256SUMS").open("x") as f:
        for p in sorted(out.iterdir()):
            if p.name != "SHA256SUMS":
                print(hashlib.sha256(p.read_bytes()).hexdigest(), " "+p.name, file=f)


if __name__ == "__main__":
    report(*(Path(a) for a in sys.argv[1:]))
