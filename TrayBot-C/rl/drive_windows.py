"""对齐轮下高差、触地、倾盘和球运动。仅对回放结果做离线分析。"""

import argparse
from pathlib import Path

import numpy as np

from drive_audit import load
from drive_mechanisms import DEG, first, gates, rounded, world
from drive_run import cases
from drive_suite import WEIGHTS
from drive_support import turns
from v8_archive import read, save


def velocity(x):
    # 20 ms trailing difference. Never use a later sample to place a zero crossing.
    v = np.full(len(x), np.nan)
    v[10:] = (x[10:].astype(float) - x[:-10]) / .02
    return v


def markers(s, d):
    """Index of the physical sample at which a change is observed."""
    h = (d["hl"] - d["hr"])*1000
    left, right = d["nl"] > 0, d["nr"] > 0
    x = (d["xl"]+d["xr"])/2
    if s["group"] == "roll":
        for i in range(s["cycles"]):
            gap = s["length"]/s["cycles"]
            start = s["start"] + i*gap
            contact = ((abs(d["hl"]) >= .001) & left) | ((abs(d["hr"]) >= .001) & right)
            k = first((x >= start) & (x < start+gap) & (abs(h) >= 2) & contact)
            if k is not None:
                yield f"pass{i+1}", k
        k = first(x >= s["start"] + s["length"])
        if k is not None:
            yield "exit", k
    else:
        k = first((abs(d["hl"]) > .001) | (abs(d["hr"]) > .001))
        if k is not None:
            yield "entry", k
    for k in turns(h, 10.):
        yield "switch", k
    for k in turns(np.convolve(d["nl"]-d["nr"], np.ones(20)/20, mode="full")[:len(h)], 50):
        yield "load", k
    for side, z in [("L",left), ("R",right)]:
        for k in np.flatnonzero(z[1:] & ~z[:-1])+1:
            if k >= 5 and k+5 <= len(z) and not z[k-5:k].any() and z[k:k+5].all():
                yield "land"+side, k


def windows(s, d, mpc=True):
    radius = np.hypot(d["bx"],d["by"])*1000
    vy, vr = velocity(d["by"])*1000, velocity(radius)
    diff = np.diff(d["plan_rate_r"], prepend=0)
    for event, k in markers(s, d):
        r = dict(event=event, ms=2*(k+1), x=d["x"][k], y=d["y"][k], v=d["v"][k],
                 yaw=d["yaw"][k], yaw_cmd=d["raw_w"][k], dh=1000*(d["hl"][k]-d["hr"][k]),
                 by=1000*d["by"][k], vy=vy[k] if k >= 10 else "",
                 outward=vr[k] if k >= 10 else "", radius=radius[k],
                 roll=d["roll"][k]*DEG, wr=d["wr"][k]*DEG)
        # From t+2 to t+200 ms, then t+202 to t+1000 ms. Never pad after termination.
        for label, a, b in [("early",1,101), ("late",101,501)]:
            sl = slice(k+a,k+b)
            z = radius[sl]
            r[label+"_ms"] = 2*len(z)
            if not len(z):
                continue
            r[label+"_peak"] = z.max()
            r[label+"_at_ms"] = 2*(z.argmax()+a)
            r[label+"_sat_ms"] = 2*d["sat_roll"][sl].sum()
            if mpc:
                r[label+"_acc_ms"] = 2*(abs(diff[sl]) >= .03999).sum()
                r[label+"_fast_ms"] = 2*d["fast"][sl].sum()
            r[label+"_tray_fy"] = abs(d["tray_fy"][sl]).max()
            r[label+"_roll_tau"] = abs(d["tau_roll"][sl]).max()
            r[label+"_pitch_tau"] = abs(d["tau_p"][sl]).max()
        yield r


# Align decision at t with the physical state at t (end of previous interval).
def aligned(d, mpc, fixed=False):
    now = ("raw_v raw_w ref_v ref_w shape_v shape_w demand_v demand_w est_v est_w gx bank "
           "imu_age ir_age ir_ok meas_bx meas_by est_vx est_vy mpc_vy imu_fy tray_fy enc_l enc_r "
           "target_p target_r goal_p goal_r plan_rate_r req_l req_r req_roll req_p lim_roll lim_p "
           "lateral spin limited braking steering fast wheel_fast recoil qp_status qp_blend "
           "world_p world_r feed_c feed_d parked").split()
    prev = ("v yaw x y hl hr nl nr pitch roll gp gr wp wr bx by tau_l tau_r tau_roll tau_p "
            "rate_r rate_p sat_roll sat_p").split()
    # No simulated state at t=0 needed here. The last available state can have no new tick.
    x = {k:d[k][1:] for k in now}
    x.update({k:d[k][:-1] for k in prev})
    x["t_ms"] = np.arange(1,len(d["v"]))*2
    if mpc and not fixed:
        x["world_p"], x["world_r"] = world(d["bank"][1:], d["est_pitch"][1:],
                                            x["target_p"], x["target_r"])
        x.update({k:v[1:].astype(int) for k,v in gates(d).items()})
        x["plan_wp"], x["plan_wr"] = world(d["bank"][1:], d["est_pitch"][1:],
                                            x["goal_p"], x["goal_r"])
    else:
        for k in ("shape_v shape_w mpc_vy plan_rate_r lateral spin limited braking steering "
                  "fast wheel_fast recoil qp_status qp_blend").split():
            del x[k]
    # Use the measured physical pose for the servo tracking comparison only.
    x["real_wp"], x["real_wr"] = world(x["roll"], x["pitch"], x["goal_p"], x["goal_r"])
    x["vy"] = velocity(x["by"])
    x["outward"] = velocity(np.hypot(x["bx"],x["by"]))
    return x


def snippets(r, d):
    # Separate local clocks for the two issues on the same sport run.
    mpc = r["arm"] == "mpc21"
    slices = []
    if mpc and r["fixed"] == "0":
        if r["group"] == "record" or r["id"] == "slope/sport-2-+1-shoulder":
            j = int(float(r["peak_s"])*1000)
            slices.append((j-2000,j+400))
    if (r["fixed"] == "0" and r["id"].startswith(("roll/alternate_step/", "roll/bank_flip/")) and
            r["id"].endswith("1--1-15-0.38-straight-+1")):
        slices.append((3600,5900))
    if r["id"] == "record/sport1":
        slices.append((8300,9700))
    if not slices:
        return
    x = aligned(d, mpc, r["fixed"] == "1")
    for a,b in slices:
        for i in np.flatnonzero((x["t_ms"] >= a) & (x["t_ms"] <= b)):
            yield rounded(dict(name=r["name"], **{k:v[i] for k,v in x.items()}))


def run(root, out):
    specs = {s["id"]:s for p in ["plan","switch"] for s in cases(WEIGHTS/(p+".jsonl.gz"))}
    events, samples = [], []
    for r in read(root/"verified.tsv.gz"):
        if r["group"] not in ("roll","record","switch","slope","cross","straight","edge","motion","traverse"):
            continue
        d = load(root,r)
        samples.extend(snippets(r,d))
        if r["fixed"] == "0":
            for row in windows(specs[r["id"]],d,r["arm"] == "mpc21"):
                events.append(rounded(dict(name=r["name"],**row)))
    save(out/"events.tsv.gz", events)
    save(out/"samples.tsv.gz", samples)
    print(len(events),"events", len(samples),"samples")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("out",type=Path)
    a = parser.parse_args()
    run(a.root,a.out)
