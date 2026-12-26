"""V7.6 单种子冻结验收。盲测目录只创建一次，分析可从原始批次重做。"""
import json
import os
from pathlib import Path
import sys

import numpy as np
from e6 import PUB, FIELDS, check, public, write, read
from e6_report import ROAD, failures, match, window
from e6_run import standard
from e6_special import fixtures
from v5 import batches, manifest
from v6_eval import models
from v6_report import road as report
from v76_accept import verify, sample, NAME
from v76pure_eval import save


def plan(folder, suite):
    blind = verify(folder / "freeze")
    if suite == "blind":
        return blind
    if suite == "public":
        return public()
    if suite == "special":
        return fixtures()
    check(suite == "half", suite)
    group = read(folder / "public/full.tsv")
    changed = {r["id"] for r in group if r["vs_mpc"] != "0"}
    close = {r["id"] for r in group if r["arm"] == NAME and any(
        r[k] and abs(float(r[k]) / limit - 1) <= .05
        for k,limit in (("speed_mae",.10),("yaw_mae",.10),("stop_mae",.05),
                        ("ball_rms_mm",30),("ball_peak_mm",100)))}
    return [dict(c, spec=dict(c["spec"], half=True)) for c in public()
            if standard(c) or c["id"] in changed | close]


def run(folder, suite):
    tests = plan(folder, suite)
    out = folder / suite
    out.mkdir()
    manifest(out / "plan.jsonl", tests)
    for j, group in enumerate(batches(tests)):
        block = out / f"{j:03}"
        block.mkdir()
        for model in models(folder / "freeze"):
            rows, data, _ = sample(group, model)
            (block / (model[0]+".json")).write_text(json.dumps(rows, allow_nan=False))
            for r, x in zip(rows, data, strict=True):
                x[r["counts"]["physics"]:] = 0
            np.save(block / model[0], data)
    (out / "complete").write_text(str(len(tests)))
    print(suite, len(tests), "completed")


def analyze(folder, suite):
    tests = plan(folder, suite)
    out = folder / suite
    check(int((out/"complete").read_text()) == len(tests), suite)
    check(list(map(json.loads,(out/"plan.jsonl").read_text().splitlines()))==tests, suite)
    arms = [a for a, _, _ in models(folder / "freeze")]
    full, shared, impact, first, native = [], [], [], [], []
    scale = 2 if suite == "half" else 1
    failed = out/"failures"
    failed.mkdir(exist_ok=True)
    for j, group in enumerate(batches(tests)):
        block = out / f"{j:03}"
        stats = {a:json.loads((block/(a+".json")).read_text()) for a in arms}
        data = {a:np.load(block/(a+".npy"),mmap_mode="r") for a in arms}
        native.extend(stats["mpc21"])
        for i,c in enumerate(group):
            scores = {a:stats[a][i] for a in arms}
            shortest = min(r["counts"]["physics"] for r in scores.values())
            for a,r in scores.items():
                check((r["arm"],r["id"])==(a,c["id"]), c)
                x = data[a][i,:r["counts"]["physics"]]
                base = dict(id=c["id"], arm=a, half=scale==2, passed=r["pass"], end=r["end"],
                            issues=r.get("issues",""), complete=all(v["end"]=="time" for v in scores.values()),
                            unanimous=all(v["pass"] for v in scores.values()),
                            vs_mpc=int(r["pass"])-int(scores["mpc21"]["pass"]))
                w = window(r,x,scale)
                match(r,w)
                full.append(dict(base,**w))
                shared.append(dict(base,**(w if len(x)==shortest else window(r,x[:shortest],scale))))
                road = r.get("road",{})
                entry = road.get("entry_s")
                speed = {}
                for lo,hi,key in ((0,200,"first200"),(200,1000,"last800")):
                    t = round(entry*1000*scale) if entry is not None else len(x)
                    speed[key] = (abs(x[t+lo*scale:t+hi*scale,1]-r["speed"]).mean()
                                  if t+hi*scale<=len(x) else None)
                impact.append(dict(id=c["id"],arm=a,**{k:road.get(k) for k in ROAD},**speed))
                if not r["pass"]:
                    failures(failed,r,x,scale)
                    first.append(dict(id=c["id"],arm=a,first=r.get("first_violation"),
                                     first_s=r.get("first_violation_s"),end=r["end"]))
    if suite=="public":
        write(out/"mpc21.tsv",native,FIELDS)
        check((out/"mpc21.tsv").read_bytes()==(PUB/"mpc21.tsv").read_bytes(), "MPC public mismatch")
    for k,rows in (("full",full),("shared",shared),("impact",impact),("failures",first)):
        if rows:
            write(out/(k+".tsv"),rows)
    report(folder,folder/"archive",suite)


def timing(folder):
    verify(folder/"freeze")
    cpu = min(os.sched_getaffinity(0))
    os.sched_setaffinity(0,{cpu})
    group = [dict(id=f"time/{i}",spec=dict(seed=0,speed=1.2,**s))
             for i,s in enumerate([dict(kind="flat",yaw=.6),dict(kind="route",grade=8,mm=10,length=6),
                                   dict(kind="step",side="left",mm=10)])]
    policies=list(models(folder/"freeze"))
    table=[]
    for repeat in range(4):
        results = {m[0]:sample(group,m,True) for m in policies}
        length = min(r["counts"]["physics"] for rows,_,_ in results.values() for r in rows)
        check(length>5000, "timing period too short")
        for arm,hz,_ in policies:
            rows,_,times=results[arm]
            ticks=np.arange(1000,length)
            for phase in ("decision","hold"):
                mask=(ticks%(1000//hz)==0)==(phase=="decision")
                v=times[:,ticks[mask]].reshape(-1,3)
                row=dict(arm=arm,cpu=cpu,repeat=repeat,phase=phase,n=len(v),common_ms=length,
                         over_1ms=int(sum(v[:,2]>1000)),fallback=sum(r.get("mpc",{}).get("fallback",0) for r in rows),
                         timeout=sum(r.get("mpc",{}).get("status",{}).get("timeout",0) for r in rows))
                for j,key in enumerate(["policy_or_solve","update","control"]):
                    y=v[v[:,j]>0,j]
                    row[key+"_p50"],row[key+"_p99"]=np.percentile(y,[50,99]) if len(y) else (None,None)
                table.append(row)
        policies=policies[1:]+policies[:1]
    save(folder/"archive/timing.tsv",table)


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    (folder/"archive").mkdir(exist_ok=True)
    for arg in sys.argv[2:]:
        if arg=="timing":
            timing(folder)
        elif arg.startswith("report-"):
            analyze(folder,arg[7:])
        else:
            run(folder,arg)
            analyze(folder,arg)
