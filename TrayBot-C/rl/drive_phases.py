"""物理步复查最先发生的偏差。诊断预警只看控制器当时可用的量，不干预驾驶。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from drive_audit import load, validate
from drive_mechanisms import gates, rounded, world
from drive_run import cases
from drive_suite import WEIGHTS, trace
from v8_archive import read, save


def heading(dx,dy,pitch,roll):
    # The left axle in the yaw-following plane is (sin(pitch) sin(roll), cos(roll)).
    return np.arctan2(-dx,dy)+np.arctan2(np.sin(pitch)*np.sin(roll),np.cos(roll))


def alarms(d, peak):
    # Keep each excursion separate. For a bad run, look for the start of the
    # excursion containing the peak, not the first earlier near miss.
    j = max(0, min(len(d["by"])-1, int(peak*500+1e-6)-1))
    r = np.hypot(d["bx"], d["by"])
    high = r[j] > .1
    last_low = np.flatnonzero(r[:j+1] <= .1)
    cross = int(last_low[-1]+1) if high and len(last_low) else j
    lo = max(0, cross-199)
    g = gates(d)
    k = np.arange(0, len(r), 5)
    ok = d["ir_ok"][k] > 0
    # The 150 ms lead comes from the optional impactGuard. Limit to Y here
    # so a large fore-aft error is not counted as a lateral warning.
    projected = d["meas_by"][k] + .15*d["est_vy"][k]
    before = (k >= lo) & (k <= cross) & ok
    hit = abs(projected) >= .1
    side = np.sign(d["by"][j])
    same = side*projected >= .1
    def lead(idx):
        return "" if not high or not len(idx) else 2*(cross+1-idx[0])
    lateral = abs(d["by"][j]) > abs(d["bx"][j])
    row = dict(cross_ms=2*(cross+1) if high else "", side=side, y_dominant=int(lateral),
               first_projection_ms=lead(k[before & same]) if lateral else "",
               fast_seen_ms=lead(np.flatnonzero(d["fast"][lo:cross+1])+lo),
               fast_at_start=int(d["fast"][lo]) if high else "",
               forecast_any_ms=10*np.sum(hit & ok),
               max_projected_mm=1000*abs(projected[ok]).max(initial=0.))
    for name in ("trigger", "no_yaw", "no_sign", "no_speed", "rate_out", "returning"):
        row[name+"_lead_ms"] = lead(np.flatnonzero(g[name][lo:cross+1])+lo)
    return row


def physical(s, r):
    half = r["dt"] == "0.5"
    end, d, a = trace(s, half, False, audit=True)
    validate(r, end, d)
    h = 4 if half else 2
    # Physical truth for samples t>0, matched to what the inner loop saw at t.
    j = np.arange(1,len(a["bank"]))
    at = j*h-1
    wp, wr = world(a["bank"][j],a["est_pitch"][j],d["target_p"][at+1],d["target_r"][at+1])
    ep, er = world(a["bank"][j],a["est_pitch"][j],d["goal_p"][at+1],d["goal_r"][at+1])
    pp, pr = world(d["roll"][at],d["pitch"][at],d["goal_p"][at+1],d["goal_r"][at+1])
    q = np.arange(0,len(a["bank"]),5)
    causes = {k:a[k][q] > 0 for k in ("edge_ball","edge_p","edge_r","edge_speed","braking")}
    causes["blind"] = (a["ir_ok"][q] == 0) & (q > 25)
    if not np.array_equal(np.logical_or.reduce(list(causes.values())), a["limited"][q] > 0):
        raise ValueError("protection timing mismatch")
    peak = float(r["peak_s"])
    markers = dict(peak=peak)
    if s["id"] in ("record/standard", "record/sport2", "record/step"):
        # Keep the same clock as the 1 ms replay even if the later path diverges.
        markers["matched"] = {"record/standard":47.108,"record/sport2":101.778,"record/step":48.022}[s["id"]]
    for label,t in markers.items():
        hz = h*500
        lo, hi = int((t-1.5)*hz), min(len(d["v"]),round(t*hz))
        if label == "matched" and (t == peak or t*hz > hi+.5):
            continue
        def array(x):
            return x[lo:hi]
        window = (at >= lo) & (at < hi)
        radius = np.hypot(d["bx"],d["by"])
        row = dict(name=r["name"], window=label, at_ms=1000*t, end=r["end"], y=d["y"][hi-1],
                   peak_mm=1000*array(radius).max(), v=d["v"][hi-1],
                   peak_roll_deg=np.degrees(abs(array(d["roll"])).max()),
                   peak_roll_tau=abs(array(d["tau_roll"])).max(),
                   peak_pitch_tau=abs(array(d["tau_p"])).max(),
                   sat_roll_ms=array(d["sat_roll"]).sum()*1000/hz,
                   sat_pitch_ms=array(d["sat_p"]).sum()*1000/hz,
                   imu_ms=a["imu_age"][1:][window].max()/1000, ir_ms=a["ir_age"][1:][window].max()/1000,
                   bank_err=np.degrees(abs(a["bank"][1:]-d["roll"][at])[window].max()),
                   pitch_err=np.degrees(abs(a["est_pitch"][1:]-d["pitch"][at])[window].max()))
        on = (q*h >= lo) & (q*h < hi)
        for cause, active in causes.items():
            row[cause+"_ticks"] = np.sum(on & active)
        row["protected_ticks"] = np.sum(on & (a["limited"][q] > 0))
        row["solved_ticks"] = np.sum(on & (a["qp_status"][q] == 2))
        eligible = q[on & (a["qp_status"][q] == 2)]
        for horizon, advance in (("near",0),("far",195)):
            src = eligible[(eligible+advance)*h <= hi]
            row[horizon+"_n"] = len(src)
            for axis in ("p","r"):
                err = a["qp_"+horizon+"_"+axis][src] - d["g"+axis][(src+advance)*h-1]
                row[horizon+"_"+axis+"_deg"] = np.degrees(abs(err).mean()) if len(src) else ""
        for axis, target, planned, ref, actual in (("r",wr,er,pr,d["wr"]),("p",wp,ep,pp,d["wp"])):
            row[axis+"_shaping_deg"] = np.degrees(abs(target-planned)[window].max())
            row[axis+"_tracking_deg"] = np.degrees(abs(ref-actual[at])[window].max())
        # Pivot O from rigid body geometry of this suite (830 - 90 - 125 mm).
        # Central second difference with 10 ms spacing in the inertial frame.
        yaw = heading(array(d["xl"]-d["xr"]),array(d["yl"]-d["yr"]),
                      array(d["pitch"]),array(d["roll"]))
        c,sn = np.cos(yaw), np.sin(yaw)
        dx = .615*np.sin(array(d["pitch"]))*np.cos(array(d["roll"]))
        dy = -.615*np.sin(array(d["roll"]))
        def acc(p):
            l = hz//100
            return (p[2*l:] - 2*p[l:-l] + p[:-2*l])/.01**2
        ax = acc(array(d["x"])+dx*c-dy*sn)
        ay = acc(array(d["y"])+dx*sn+dy*c)
        row["pivot_lateral"] = abs((ay*c[h*5:-h*5]-ax*sn[h*5:-h*5])).max()
        for side in ["l","r"]:
            z = (array(d["n"+side]) <= 0)
            row["air_"+side+"_ms"] = z.sum()*1000/hz
        for axis in ["roll","p"]:
            row["longest_"+axis+"_ms"] = (np.diff(np.r_[-1,np.flatnonzero(array(d["sat_"+axis]) == 0),hi-lo])-1).max()*1000/hz
        yield rounded(row)


def run(root,out):
    alerts, selected = [], []
    specs = cases()
    for r in read(root/"verified.tsv.gz"):
        if r["arm"] != "mpc21" or r["fixed"] != "0":
            continue
        d = load(root,r)
        alerts.append(rounded(dict(name=r["name"], **alarms(d,float(r["peak_s"])))))
        if r["group"] == "record" or r["id"] == "slope/sport-2-+1-shoulder" or (
                r["group"] == "roll" and r["id"].endswith("1--1-15-0.38-straight-+1")):
            selected.append(r)
    save(out/"alerts.tsv.gz", alerts)
    def replay(r):
        return list(physical(specs[int(r["key"].split("-")[0])],r))
    with ThreadPoolExecutor(3) as pool:
        cases_used = [row for group in pool.map(replay, selected) for row in group]
    save(out/"physical.tsv", cases_used)
    print(len(alerts),"warning clocks",len(cases_used),"physical windows")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("out",type=Path)
    a = parser.parse_args()
    run(a.root,a.out)
