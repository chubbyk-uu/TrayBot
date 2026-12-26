"""V7.6 同场驾驶，复查锁存切换、128 秒驻车和三次停走后的稳球表现。"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import sys

import numpy as np
import v76_native
from e6 import check, ROOT, REF
from manual import run, measure, fingerprint
from v41_idle import measure as rest
from v41_restart import sequence
from v6_eval import models
from v76_accept import verify, NAME
from v76pure_eval import save
from v76tray import frozen_chassis
from v76tray_eval import cases, evaluate, simulate


def driving(folder):
    verify(folder/"freeze")
    out = folder/"driving"
    out.mkdir()
    w = frozen_chassis()
    policies = list(models(folder/"freeze"))
    deck = next(weights for name, _, weights in policies if name == NAME)
    plan = list(cases())
    manual = [c for c in plan if c[2] is not None]
    hold = [c for c in plan if c[0].startswith("park/")]
    relaunch = json.loads((REF/"rl-v41-dual/seal.json").read_text())["drives"]
    for c in relaunch:
        if c["id"].startswith("restart"):
            cmd = sequence(c["seed"], c["sport"])
            check(fingerprint(cmd) == c["sha256"], c["id"])
            manual.append(("repeat/"+c["id"],c,cmd))
    check(len(manual)==44 and len(hold)==18, "驾驶工况数")
    save(out/"inputs.tsv",[dict(case=k,sha256=fingerprint(a),n=len(a),seed=s["seed"],sport=s["sport"],
                                  arena=s["arena"]) for k,s,a in manual])

    def one(job):
        (case, spec, cmd), half, (arm,_,t) = job
        if t is None:
            m,x,_ = run(spec,("mpc21",np.empty(0,"f")),half,cmd,enhanced=True)
        else:
            m,x = simulate(w,t,half,(case,spec,cmd))
        row = measure(spec,arm,half,m,x,cmd)
        group = case.split("/")[0]
        if group=="manual":
            group = spec["id"] if spec["id"].startswith("pad") else "sport" if spec["sport"] else "standard"
        if group=="repeat":
            group += "-sport" if spec["sport"] else "-standard"
        row.update(case=case,group=group,seconds=m["duration_s"])
        if arm==NAME:
            np.savez_compressed(out/f"{case.replace('/','_')}-{int(half)}.npz",
                                cmd=cmd,x=x[:,:22].astype("f"),parked=x[:,25].astype(bool))
        stops=[]
        if m["end"]=="time":
            ends = (18000,34000,50000) if group.startswith("repeat") else (
                (44000,86000,128000) if group=="restart" else (len(x),))
            for end in ends:
                for n in (4000,24000):
                    if end>=n and not np.any(x[end-n:end,8:10]):
                        seg=x[end-n:end]
                        stops.append(dict(arm=arm,half=half,case=case,ms=end,window=n,
                                          speed_abs=abs(seg[:,6]).mean(),**rest(seg)))
        return row,stops

    def stationary(job):
        (case,s,_),half,mode = job
        if mode=="start":
            _,x=simulate(w,deck,half,(case,s,None))
        else:
            cmd=np.zeros((12800,2))
            cmd[200:900]=[1.2,.6]
            raw,x=v76_native.free_eval(str(ROOT),json.dumps(dict(kind="flat",speed=1.2,height=s["height"],
                         mode=s["mode"],seed=s["seed"],half=half)),w,cmd,deck)
            check(json.loads(raw)["valid"],case)
        check(len(x)==128000 and np.isfinite(x).all(),case)
        switches=np.flatnonzero(np.diff(x[:,25]))+1
        check(len(switches)==(1 if mode=="start" else 3) and x[-1,25]==1,case)
        k=switches[-1]
        jumps=np.rad2deg(abs(x[k,22:24]-x[k-1,22:24]))
        a=np.column_stack((x[:,10],x[:,11]))
        delta=np.diff(a[np.arange(0,128001,16000).clip(max=len(x)-1)],axis=0)
        return [dict(case=case,half=half,mode=mode,window=n,latch_ms=int(k),
                     jump_deg=jumps.max(),signed=x[:,6].mean(),absolute=abs(x[:,6]).mean(),
                     net_mm=1000*np.linalg.norm(a[-1]),after_lock_mm=1000*np.linalg.norm(a[-1]-a[k]),
                     after_lock_peak=1000*np.linalg.norm(x[k:,2:4],axis=1).max(),
                     **{f"dx{i}":v[0] for i,v in enumerate(delta)},**rest(x[-n:])) for n in (4000,24000)]

    with ThreadPoolExecutor(16) as pool:
        scores=list(pool.map(evaluate,[(out,"ema",w,deck,h,c) for h in (False,True) for c in plan]))
        save(out/"development.tsv",scores)
        jobs=[(c,h,m) for h in (False,True) for m in policies for c in manual]
        results=list(pool.map(one,jobs))
        save(out/"manual.tsv",[r for r,_ in results])
        save(out/"stops.tsv",[r for _,group in results for r in group])
        jobs=[(c,h,mode) for h in (False,True) for c in hold for mode in ("start","after-turn")]
        save(out/"parking.tsv",[r for group in pool.map(stationary,jobs) for r in group])
    print("development",len(scores),"drive",len(results),"parking",len(jobs))


if __name__=="__main__":
    driving(Path(sys.argv[1]))
