"""按内环时钟复盘手柄驾驶。离线统计，不改变原评分、物理状态或控制输入。"""

import argparse
from collections import defaultdict
from pathlib import Path

import numpy as np

from drive_audit import load
from v8_archive import read, save

HZ = 500
DEG = 180 / np.pi


def world(bank, pitch, gp, gr):
    """车头随动水平系下的盘面法线。两个关节有先后顺序。"""
    y = np.cos(bank)*np.sin(gr) + np.sin(bank)*np.cos(gp)*np.cos(gr)
    z = np.cos(bank)*np.cos(gp)*np.cos(gr) - np.sin(bank)*np.sin(gr)
    return pitch + np.arctan2(np.sin(gp)*np.cos(gr), z), np.arcsin(y.clip(-1, 1))


def first(x, start=0, count=1):
    k = np.flatnonzero(x[start:])
    if not len(k):
        return None
    if count == 1:
        return int(start+k[0])
    ok = np.flatnonzero(k[count-1:]-k[:len(k)-count+1] == count-1) if len(k) >= count else []
    return int(start+k[ok[0]]) if len(ok) else None


def response(d):
    row = {}
    for phase, shift in (("ref", 0), ("shape", 0), ("demand", 0),
                         ("profile", 0), ("axle", 0), ("car", 2)):
        v = d["v" if phase == "car" else phase+"_v"]
        w = d.get("yaw" if phase == "car" else phase+"_w")
        for name, start, event in [("start", 1, v >= 1), ("stop", 5, abs(v) <= .05),
                                   ("reverse", 24, None if w is None else w <= 0)]:
            if event is None:
                continue
            i = first(event[:(start+3)*HZ], start*HZ, 25)
            row[phase+"_"+name] = "" if i is None else 2*(i-start*HZ)+shift
    for label, event in (("pitch_1deg", d["pitch"] > 1/DEG), ("forward_005", d["v"] > .05)):
        i = first(event[:3*HZ], HZ, 25)
        row[label] = "" if i is None else 2*(i+1-HZ)
    row["min_start_v"] = d["v"][HZ:3*HZ].min()
    row["min_brake_v"] = d["v"][5*HZ:8*HZ].min()
    row["brake_max_m"] = d["x"][5*HZ:8*HZ].max()-d["x"][5*HZ-1]
    return row


def gates(d):
    """只在原轨迹旁路复算。返回本拍满足条件，区别于触发后的 300 ms 保持。"""
    lat = d["lateral"] > 0
    speed = abs(d["est_v"]) > 1.6
    gx = abs(d["gx"]) > .3
    yaw = abs(d["est_w"]-d["demand_w"]) > .5
    outward = d["bank"]*d["gx"] >= 0
    return dict(trigger=lat & speed & gx & yaw & outward,
                no_yaw=lat & speed & gx & outward,
                no_sign=lat & speed & gx & yaw,
                no_speed=lat & gx & yaw & outward,
                rate=lat & gx, rate_out=lat & gx & outward,
                returning=lat & gx & ~outward)


def forecast(d, start, end):
    # At tick i the delivered solution was computed at i-5. Its one-step
    # prediction targets time i, and its final prediction targets i+195.
    # Truth saved in slot i-1 is the state at the start of tick i.
    i = np.arange(0, end, 5)
    i = i[(i >= max(start, 5)) & (d["qp_status"][i] == 2)]
    if len(i) and not np.array_equal(d["qp_sample"][i], ((i-5)*2000).astype(np.float32)):
        raise ValueError("unexpected solution age")
    r = {}
    for name, advance in (("near", 0), ("far", 195)):
        k = i[i+advance <= end]
        r[name+"_n"] = len(k)
        for axis in ("x", "y"):
            err = d["qp_"+name+"_"+axis][k] - d["b"+axis][k+advance-1]
            r[name+"_"+axis+"_mm"] = np.mean(abs(err))*1000 if len(k) else ""
    return r


def mechanism(d, win, j):
    q = d["qp_status"][::5].astype(int)
    stats = dict(zip(("off", "waiting", "solved", "missing", "timeout", "infeasible",
                      "invalid", "stale"), np.bincount(q, minlength=8), strict=True))
    # exchange() can also mark a solution Missing because a protection is active.
    blind = d["ir_ok"][::5] == 0
    limited = d["limited"][::5] > 0
    if not np.array_equal(q == 3, blind | limited):
        raise ValueError("MPC eligibility mismatch")
    stats.update(blind=blind.sum(), protected_valid=(limited & ~blind).sum())
    g = gates(d)
    t = np.arange(len(d["v"]))
    active = t - np.maximum.accumulate(np.where(g["trigger"], t, -150)) < 150
    if not np.array_equal(active, d["fast"] > 0):
        raise ValueError("roll timer mismatch")
    req = abs(d["target_r"]) >= d["soft"]
    limit = abs(d["goal_r"]) >= d["soft"]-1e-6
    other = dict(trim=(abs(d["trim_l"])+abs(d["trim_r"]))>0,
                 descent=(abs(d["drop_l"])+abs(d["drop_r"]))>0,
                 servo32=(d["lateral"] > 0) & (d["spin"] > 0),
                 fallback=d["qp_status"] != 2,
                 rate_limit=abs(np.diff(d["plan_rate_r"], prepend=0)) >= .03999,
                 **g)
    for name in ("limited", "guarded", "degraded", "braking", "steering", "lateral", "spin",
                 "unloading", "load_response", "wheel_fast", "fast", "recoil", "load_mismatch",
                 "spin_yaw", "impact_guard"):
        other[name] = d[name] > 0
    for name, x in other.items():
        stats[name+"_ms"] = 2*np.count_nonzero(x)
        stats[name+"_pre_ms"] = 2*np.count_nonzero(x[win])
    k = np.arange(max(1, win.start), j+1)
    stats.update(q_request_ms=2*req[win].sum(), q_limit_ms=2*limit[win].sum(),
                 max_ev=abs(d["est_v"][k]-d["v"][k-1]).max(initial=0.),
                 max_ew=abs(d["est_w"][win]-d["demand_w"][win]).max(),
                 max_gx=abs(d["gx"][win]).max(), max_v=abs(d["est_v"][win]).max(),
                 max_bank=abs(d["bank"][win]).max()*DEG,
                 max_lead=abs(d["est_vy"][win]-d["mpc_vy"][win]).max(),
                 max_plan=abs(d["target_r"][win]-d["goal_r"][win]).max()*DEG,
                 max_servo=abs(d["goal_r"][k]-d["gr"][k-1]).max(initial=0.)*DEG,
                 max_course=abs(d["heading"]).max(), max_bias=abs(d["bias"]).max(),
                 **forecast(d, win.start, j+1))
    return stats


def compare(group):
    n = min(len(d["v"]) for d in group.values())
    ref = group["mpc21"]
    for arm, d in group.items():
        if not all(np.array_equal(d[k][:n], ref[k][:n]) for k in ("raw_v", "raw_w", "ref_w")):
            raise ValueError("different driver or yaw reference")
        def mae(key, source, target):
            return np.mean(abs(d[key][:n]-source[target][:n]), dtype=np.float64)
        yield arm, dict(n=n, raw_v=mae("v", d, "raw_v"), raw_w=mae("yaw", d, "raw_w"),
                        own_v=mae("v", d, "ref_v"), shared_v=mae("v", ref, "ref_v"),
                        shared_w=mae("yaw", ref, "ref_w"), a_nom=d["a_nom"][0],
                        max_diff=abs(d["ref_v"][:n]-ref["ref_v"][:n]).max())


def rounded(r):
    return {k: round(float(v), 7) if isinstance(v, (float, np.floating)) else v
            for k, v in r.items()}


def analyze(root, out):
    out.mkdir()
    groups = defaultdict(dict)
    for r in read(root/"verified.tsv.gz"):
        groups[r["id"], r["fixed"], r["dt"]][r["arm"]] = r
    comparison, control, timing = [], [], []
    for (key, fixed, dt), rows in groups.items():
        ds = {a: load(root, r) for a, r in rows.items()}
        for a, metrics in compare(ds):
            comparison.append(rounded(dict(name=rows[a]["name"], id=key, fixed=fixed,
                                           arm=a, dt=dt, **metrics)))
        if fixed == "1":
            continue
        r, d = rows["mpc21"], ds["mpc21"]
        # Floor to the last full 2 ms block up to the physical ball peak.
        j = max(0, int(float(r["peak_s"])*HZ + 1.e-6)-1)
        win = slice(max(0, j+1-2*HZ), j+1)
        row = {k:r[k] for k in ("name", "id", "group", "sport", "dt", "end", "seconds",
                                 "peak_s", "peak_y", "peak_mm", "roll_sat_ms", "wheel_sat_ms")}
        control.append(rounded(dict(**row, **mechanism(d, win, j))))
        if r["group"] == "response":
            timing.append(dict(id=key, dt=dt, **response(d)))
    save(out/"comparison.tsv.gz", comparison)
    save(out/"control.tsv.gz", control)
    save(out/"response.tsv", timing)
    print(len(control), "MPC", len(comparison), "replays")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    analyze(args.root, args.out)
