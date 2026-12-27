"""实际轮下高差、承载交换、横滚与球横移分开记。事后分析不反馈给控制器。"""

import argparse
from pathlib import Path

import numpy as np
from drive_detail import HZ, data, lane
from drive_run import cases
from v8_archive import read, save


def turns(x, band):
    pos = np.flatnonzero(abs(x) >= band)
    if not len(pos):
        return pos
    return pos[1:][np.sign(x[pos[1:]]) != np.sign(x[pos[:-1]])]


def motion(d):
    # Rz(heading) Ry(pitch) Rx(roll) projects the axle-to-pivot link.
    yaw = np.arctan2(d["xr"]-d["xl"],d["yl"]-d["yr"]).astype(float)
    c, s = np.cos(yaw), np.sin(yaw)
    dx = .615*np.sin(d["pitch"])*np.cos(d["roll"])
    dy = -.615*np.sin(d["roll"])
    x, y = d["x"] + dx*c - dy*s, d["y"] + dx*s + dy*c
    def acc(a):
        return (a[4:]-2*a[2:-2]+a[:-4]) / .01**2
    z = slice(2,-2)
    side = acc(y)*c[z] - acc(x)*s[z]
    # Centered 20 ms roll and lateral ball speed, 40 ms mean load.
    roll = np.degrees(d["roll"])
    h = (d["hl"]-d["hr"])*1000
    by = 1000*d["by"]
    load = np.convolve(d["nl"]-d["nr"], np.ones(9)/9, "same")
    return dict(height=h, load=load, roll=roll, by=by,
                lateral=np.r_[np.nan,np.nan,side,np.nan,np.nan],
                roll_rate=np.r_[np.nan,np.nan,(roll[4:]-roll[:-4])/.02,np.nan,np.nan],
                by_rate=np.r_[np.nan,np.nan,(by[4:]-by[:-4])/.02,np.nan,np.nan])


def span(a, lo, hi):
    return a[max(0,lo):min(hi,len(a))]


def window(d, m, j):
    # Retain sign both before and after a support change. The previous 2 s
    # may contain several events; the excursion alone is not a causal attribution.
    lo = max(0,j-400)
    h = m["height"][lo:j+1]
    w = slice(lo,j+1)
    r = m["roll"][w]
    vy = m["by_rate"][w]
    l, t = d["nl"][w], d["nr"][w]
    load = m["load"][w]
    return dict(t=(j+1)/HZ, x=d["x"][j], y=d["y"][j], lane=lane(d["y"][j]),
                h_min=h.min(), h_max=h.max(), h_end=h[-1], flips=len(turns(h, 10.)),
                load_flips=len(turns(load, 50.)), one_air_ms=5*np.count_nonzero((l>0)^(t>0)),
                h_change_400=max(abs(h[80:]-h[:-80]),default=0),
                roll_min=r.min(), roll_max=r.max(), roll_flips=len(turns(r, 1.5)),
                roll_rate=np.nanmax(abs(m["roll_rate"][w])),
                by_min=m["by"][w].min(), by_max=m["by"][w].max(),
                by_speed=np.nanmax(abs(vy)), lat_peak=np.nanmax(abs(m["lateral"][w])),
                y_end=m["by"][j], roll_sat_ms=d["sat_roll"][w].sum()*5,
                pitch_sat_ms=d["sat_p"][w].sum()*5,
                roll_error=np.degrees(abs(d["goal_r"][w]-d["gr"][w]).max()),
                roll_shape=np.degrees(abs(d["target_r"][w]-d["goal_r"][w]).max()))


def capture(root):
    records, windows, flips = [], [], []
    for row in read(root/"scores.tsv.gz"):
        if row["group"] not in ("switch","roll","record","motion","edge","cross"):
            continue
        key = row["key"]
        d = data(root,key)
        m = motion(d)
        radius = 1000*np.hypot(d["bx"],d["by"])
        j = int(abs(m["roll"]).argmax() if int(row["fixed"]) else radius.argmax())
        windows.append(dict(key=key, **window(d,m,j)))
        if row["group"]=="record" and row["arm"]=="mpc21" and not int(row["fixed"]):
            for i in range(max(0,j-600),min(len(radius),j+101)):
                records.append(dict(key=key,t=(i+1)/HZ, **{k:v[i] for k,v in m.items()},
                                    **{k:d[k][i] for k in ("x","y","nl","nr","raw_v","raw_w",
                                     "v","yaw","wr","goal_r","gr","tau_roll")}))
        if row["group"] not in ("switch","record") or int(row["fixed"]):
            continue
        for i in turns(m["height"],10):
            if lane(d["y"][i])!="cross":
                continue
            # Require both signs in the last second, avoiding unrelated features.
            h = span(m["height"],i-HZ,i+1)
            if h.min()>-10 or h.max()<10:
                continue
            r = span(radius,i-100,i+101)
            flips.append(dict(key=key,t=(i+1)/HZ, height=m["height"][i],
                              x=d["x"][i], y=d["y"][i], span_ms=5*len(r),
                              roll=d["roll"][i], by=m["by"][i],vy=m["by_rate"][i],
                              peak_mm=r.max()))
    save(root/"support.tsv.gz",windows)
    save(root/"flips.tsv.gz",flips)
    if records:
        save(root/"record-windows.tsv.gz",records)
    print("windows",len(windows),"flips",len(flips))


def training(out):
    from drive_coverage import policies
    from drive_motion import training_bank
    from drive_suite import trace
    from concurrent.futures import ThreadPoolExecutor
    actor = policies()["sac"]
    def measure(s):
        end, d = trace(s,False,False,actor)
        r = 1000*np.hypot(d["bx"],d["by"])
        h = 1000*(d["hl"]-d["hr"])
        return dict(seed=s["seed"], task=s["task"], sport=int(s["sport"]),rank=s["station_order"][0],
                    height=s["height"],mode=s["mode"],direction=s["direction"],end=end,
                    peak_mm=r.max(), reached=int(d["x"].max()>=-20), diff_mm=abs(h).max(),
                    reverse=len(turns(h,10)), tilt=np.degrees(d["lean"].max()))
    with ThreadPoolExecutor(6) as pool:
        table=list(pool.map(measure,training_bank(11, fixed=False)))
    save(out/"shoulder-train.tsv",table)
    print(len(table),sum(r["reached"] for r in table),sum(r["reverse"]>0 for r in table))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("--train-check",action="store_true")
    args = p.parse_args()
    if args.train_check:
        training(args.root)
    else:
        capture(args.root)
