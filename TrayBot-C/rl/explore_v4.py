"""E3 初选探索尺度，区分当拍送达扰动与整车闭环后果。"""
import argparse
import json
from pathlib import Path

import numpy as np

from bc_eval import table
from e0 import ROOT, STAND, load_plan, new_run_target
from v4 import baseline, roll
from vibration import high_band

KNEE = json.loads((ROOT/"hardware.json").read_text())["d250"]["wheel_motor"]["knee_rpm"]*np.pi/30
GRID = [(0,0),(.01,0),(.02,0),(.05,0),(.08,0),(0,.005),(0,.01),(0,.02),(0,.05),(.01,.005),(.02,.01)]


def windows(c, start):
    if c["id"]==STAND["id"]:
        return [("stand",12000,16000)]
    phases = [("idle",1000,2000),("stop",15000,16000)]
    if c["spec"]["kind"]=="flat":
        phases.append(("cruise",7000,8000))
    elif start is not None:
        a = round(start*1000)
        phases.extend([("impact",a,a+200),("recovery",a+200,a+1000)])
    return phases


def stats(t, raw):
    # t is on the 1 ms motor clock, raw on the 5 ms policy clock.
    applied, direct = t[:,16:20], t[:,16:20]-t[:,12:16]
    data = high_band(applied)
    rms = lambda a: float(np.sqrt(np.mean(a*a)))
    data.update(ball_mm=rms(t[:,24])*1000, body_rate=rms(t[:,25]),tray_rate=rms(t[:,26]),
                slew=rms(np.diff(applied,axis=0))*1000)
    for size in (100,200,500):
        n = len(direct)//size
        common = direct[:n*size,:2].mean(axis=1)
        data[f"common_{size}ms"] = rms(common.reshape(n,size).mean(axis=1)) if n else "NA"
    for j, name in enumerate(("left","right","pitch","roll")):
        if j < 2:
            rate = t[:,20+j]
            data[name+"_derated"] = np.mean((abs(rate)>KNEE) & (rate*t[:,4+j]>0))
        data[name+"_raw"]=rms(raw[:,j])
        data[name+"_request"]=rms(t[:,4+j]-t[:,j])
        data[name+"_sent"]=rms(direct[:,j])
        data[name+"_clip"]=np.mean(np.abs(t[:,4+j]-t[:,8+j])>1e-6)
    return data


def run(out, seed, grid=GRID):
    out.mkdir(parents=True)
    w = baseline()
    rows, details = [], []
    plan = load_plan()
    entry = {}
    for wheel,gimbal in grid:
        sigma = [wheel,wheel,gimbal,gimbal]
        rng = np.random.default_rng(seed)
        for k,part in enumerate(([STAND],plan[:24],plan[24:])):
            b = roll(part,w,rng,sigma,stand=k==0,record=True)
            for j,(c,r) in enumerate(zip(part,b.rows,strict=True)):
                name = c["id"]
                tag = dict(wheel=wheel,gimbal=gimbal,id=name)
                rows.append(dict(**tag,passed=r["pass"],**{q:r[q] if r[q] is not None else "NA" for q in
                    ("end","duration_s","ball_rms_mm","ball_peak_mm","speed_mae","yaw_mae","stop_mae")}))
                if not wheel and not gimbal:
                    entry[name]=r.get("road",{}).get("entry_s")
                t = b.trace[j]
                for phase,a,z in windows(c,entry[name]):
                    if round(1000*r["duration_s"])>=z:
                        # Include decisions already held at the start of a window.
                        raw = (b.raw[j]-b.mu[j]).repeat(5,axis=0)[a:z]
                        details.append(dict(**tag,phase=phase,**stats(t[a:z],raw)))
            del b
    table(out/"scan.tsv",rows)
    table(out/"spectra.tsv",details)
    print(len(rows),"episodes",len(details),"complete windows",seed)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out",type=Path,required=True)
    ap.add_argument("--seed",type=int,default=1400001)
    ap.add_argument("--e4b",action="store_true")
    args=ap.parse_args()
    if not new_run_target(args.out):
        ap.error("需要 run/ 下的新目录")
    run(args.out,args.seed, [(0,0),(.02,.01),(.03,.01),(.04,.015),(.05,.02)] if args.e4b else GRID)
