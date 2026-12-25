"""2a-R 与原 2a 末批同场对照。不让新一轮的通过情况改变固定 30 场。"""
import gzip
import json
import shutil
from pathlib import Path

import numpy as np
from v76pure_eval import save
from v76pure_report import read
from v76pure_road_report import pack

BASE = Path("reference/rl-v76/pure/tray-flat")
KEYS = ("end", "passed", "issues", "seconds", "rms", "peak", "speed", "yaw", "stop",
        "net_mm", "pitch", "roll", "torque3")


def pair(old, new, reference):
    def index(rows):
        values = [r for r in rows if r["arm"] == "ema"]
        data = {(r["half"], r["id"]): r for r in values}
        assert len(data) == len(values)
        return data

    a, b = index(old), index(new)
    assert a.keys() == b.keys()
    fixed = {(s["half"], "road/" + s["id"]) for s in reference if s["shared"] == "True"}
    assert fixed <= a.keys()
    pairs = []
    for key, r in a.items():
        s = b[key]
        assert (r["group"], r["seed"], r["target"]) == (s["group"], s["seed"], s["target"])
        if key in fixed:
            assert r["passed"] == "True"
        z = dict(half=r["half"], group=r["group"], id=r["id"], seed=r["seed"], target=r["target"], fixed30=key in fixed,
                 shared=r["passed"] == s["passed"] == "True",
                 delta=int(s["passed"] == "True") - int(r["passed"] == "True"))
        for tag, row in (("base", r), ("test", s)):
            z.update({tag + "_" + k: row[k] for k in KEYS})
        pairs.append(z)
    return pairs


def summarize(rows):
    groups = []
    for half in ("False", "True"):
        a = [r for r in rows if r["half"] == half]
        by_group = {g: [r for r in a if r["group"] == g] for g in sorted({r["group"] for r in a})}
        by_group["fixed30"] = [r for r in a if r["fixed30"]]
        by_group["shared_road"] = [r for r in by_group["road"] if r["shared"]]
        by_group["fast"] = [r for r in by_group["M3"] if float(r["target"]) == 3]
        assert len(by_group["fixed30"]) == 30 and len(by_group["fast"]) == 10
        for group, g in by_group.items():
            for tag in ("base", "test"):
                s = dict(half=half, group=group, arm=tag, n=len(g),
                         passed=sum(r[tag+"_passed"] == "True" for r in g))
                for key in KEYS[4:]:
                    x = [float(r[tag+"_"+key]) for r in g if r[tag+"_"+key]]
                    s[key+"_n"] = len(x)
                    s[key] = np.mean(x) if x else None
                    s[key+"_max"] = max(x) if x else None
                s["complete"] = sum(r[tag+"_end"] == "time" for r in g)
                groups.append(s)
    return groups


def verify_training(base, root):
    cfg = json.loads((root/"config.json").read_text())
    assert cfg.pop("tray_park_scale") == .2 and cfg.pop("tray_park_floor") == .005
    assert cfg == json.loads((base/"config.json").read_text())
    assert (base/"initial.npy").read_bytes() == (root/"initial.npy").read_bytes()
    with gzip.open(base/"course.jsonl.gz") as f, gzip.open(root/"course.jsonl.gz") as g:
        assert f.read() == g.read()
    rows = read(root/"updates.tsv")
    assert len(rows) == 3200
    for r in rows:
        assert int(r["parked_n"]) >= int(r["scaled_n"]) >= int(r["quiet_n"])
        assert float(r["tray_ratio_error"]) < 2e-4
        assert all(float(r[k]) <= .01 for k in r if k.endswith("_kl") and r[k])
        for k in ("pitch", "roll"):
            hi = float(r[k+"_std"])
            lo = float(r["quiet_"+k])
            assert min(.005, hi) - 1e-8 <= lo <= hi
            if int(r["quiet_n"]):
                assert abs(lo - min(hi, max(.005, .2*hi))) < 1e-7
    return rows


def gates(summary):
    # Existing "proceed" checks a single 830 mm vehicle. Keep the original
    # table intact and explicitly report this experiment's 18-vehicle gate.
    required = dict(motion=69, park=18, stand=24, restart=6, standard=20, push=2)
    result = []
    for s in summary:
        if s["arm"] == "ema":
            ok = {k: int(s[k]) == n for k, n in required.items()}
            ok.update(fast=s["fast"] == "True", main_pitch=float(s["pitch"]) < .2)
            result.append(dict(half=s["half"], **ok, passed=all(ok.values())))
    assert {s["half"] for s in result} == {"False", "True"} and len(result) == 2
    return result


def report(d, out):
    verify_training(BASE, d/"train")
    rows = pair(read(BASE/"scores.tsv.gz"), read(d/"final/scores.tsv"), read(BASE/"pairs.tsv.gz"))
    assert len(rows) == 386
    save(out/"paired-2a.tsv", rows)
    pack(out/"paired-2a.tsv", out/"paired-2a.tsv.gz")
    (out/"paired-2a.tsv").unlink()
    save(out/"groups-2a.tsv", summarize(rows))
    save(out/"gate-2a.tsv", gates(read(out/"summary.tsv")))
    for r in rows:
        if r["delta"] < 0 or (r["group"] == "park" and r["test_passed"] == "False"):
            name = str(int(r["half"] == "True")) + "-" + r["id"].replace("/", "_") + ".npz"
            shutil.copyfile(d/"final"/name, out/name)
    pack(d/"smoke/updates.tsv", out/"smoke.tsv.gz")
    save(out/"noise-check.tsv", read(d/"check.tsv"))
    compare_response(BASE, out)
    plot(BASE, out)


def compare_response(base, out):
    # Distinguish a smaller response to the same ball measurements from a
    # smaller input range on the new closed-loop trajectory.
    from v76tray import frozen_chassis
    from v76tray_probe import probe
    w = frozen_chassis()
    records = []
    for folder, other, source, alternate in ((base, out, "2a", "2a-R"), (out, base, "2a-R", "2a")):
        log = read(folder/"updates.tsv.gz")[-1]
        sigma = np.array([float(log[k]) for k in ("pitch_std", "roll_std")])
        for half in (False, True):
            s = probe(w, np.load(folder/"ema.npy"), half, 3200, sigma, other=np.load(other/"ema.npy"))
            archived = next(r for r in read(folder/"sensitivity.tsv")
                            if r["batch"] == "3200" and r["half"] == str(half))
            for prefix, policy in (("", source), ("other_", alternate)):
                row = dict(half=half, observations=source, policy=policy)
                for axis in ("pitch", "roll"):
                    for feature in ("ball", "position", "velocity"):
                        for metric in ("held", "rms"):
                            k = f"{axis}_{feature}_{metric}"
                            row[k] = s[prefix+k]
                            if not prefix:
                                assert abs(row[k]-float(archived[k])) < 1e-6
                records.append(row)
    save(out/"same-input.tsv", records)


def plot(base, out):
    from v73_plot import AMBER, GREY, SEA, plt, setup
    setup()
    fig, axes = plt.subplots(2, 2, figsize=(11.6, 7))
    fig.subplots_adjust(left=.08, right=.96, bottom=.11, top=.78, wspace=.20, hspace=.43)
    fig.text(.05, .92, "缩小驻车探索后，云台还会慢摆吗？", fontsize=19, weight="bold")
    fig.text(.05, .855, "D250   /   830 mm   /   固定质量   /   1 ms 仿真   /   关探索复测",
             color=GREY)
    for root, name, color in ((base, "2a", AMBER), (out, "2a-R", SEA)):
        logs = read(root/"progress.tsv")
        idle = [r for r in read(root/"idle.tsv.gz") if r["arm"] == "3200" and r["half"] == "False"]
        assert len(idle) == 5
        for col, (k, label) in enumerate((("pitch", "俯仰"), ("roll", "横滚"))):
            for a, values, data, desc in (
                (axes[0, col], [int(r["batch"]) for r in logs], logs, "各批复测末 24 秒"),
                (axes[1, col], [r["start"]+"–"+r["until"] for r in idle], idle, "末批 128 秒驻车分段"),
            ):
                a.plot(values, [float(r[k]) for r in data], "-o", ms=4, color=color, label=name)
                a.set_title(f"{desc}  ·  {label}标准差（°）", loc="left", weight="bold", pad=10)
    for i, ax in enumerate(axes.flat):
        if i % 2 == 0:
            ax.axhline(.2, color=GREY, lw=1, ls="--")
        ax.set_ylim(bottom=0)
        ax.grid(axis="y", color="#dce4e7")
        ax.tick_params(length=0)
        ax.legend(loc="best", frameon=False, fontsize=9)
    fig.text(.5, .036, "上排横轴为训练批次，下排为仿真时间段（秒）。虚线为俯仰验收上限。", ha="center", color=GREY)
    fig.savefig(out/"park.png", dpi=150)
    plt.close(fig)
