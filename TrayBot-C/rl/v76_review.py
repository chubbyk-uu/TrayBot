"""只读汇总 V7.6 验收，核对原生评分和共同存活窗口，保留临界失败与切换数据。"""
import json
import sys
from pathlib import Path
from collections import defaultdict
from statistics import mean
import shutil

import numpy as np

from e6 import check, digest, read
from e6_run import standard
from v41_dual_report import compress
from v76_accept import NAME, BASE, verify
from v76pure_eval import save
from v76pure_report import read as unpack


def detailed(d, suite):
    src, out = d/suite, d/"archive"
    plan = list(map(json.loads,(src/"plan.jsonl").read_text().splitlines()))
    data = {(r["arm"],r["id"]):r for r in read(src/"full.tsv")}
    check(len(plan)*4==len(data),suite)
    if suite=="half":
        check(sum(map(standard,plan))==16,"混合路")
    if suite=="blind":
        check(plan==verify(d/"freeze"),"留出")
    first = src/"failures.tsv"
    if first.exists():
        compress(first,out/f"{suite}-failures.tsv.gz")
    tiers, contrasts, event, impact = defaultdict(list), [], {}, []
    for block in sorted(src.glob("[0-9]*")):
        for file in sorted(block.glob("*.json")):
            arm=file.stem
            logs=json.loads(file.read_text())
            trace=np.load(file.with_suffix(".npy"),mmap_mode="r")
            scale=2 if suite=="half" else 1
            for i,r in enumerate(logs):
                item=plan[int(block.name)*24+i]
                cid=item["id"]
                check(r["id"]==cid and r["arm"]==arm, (suite,cid))
                tier, family, _=cid.split("/",2)
                score=data[arm,cid]
                check(str(r["pass"])==score["passed"] and r["end"]==score["end"],cid)
                if arm==NAME and not r["pass"]:
                    reason=r.get("first_violation",r["end"])
                    event.setdefault((tier,reason),cid)
                x=trace[i,:r["counts"]["physics"]]
                if family=="slope":
                    e=x[4500*scale:5800*scale,1]-r["speed"]
                    if len(e)==1300*scale:
                        check(abs(abs(e).mean()-float(score["speed_mae"]))<1e-8,cid)
                        tiers[tier,item["spec"]["kind"],arm].append((float(e.mean()),r["pass"],r["speed_mae"]))
                if tier=="M4":
                    ref=json.loads((block/"mpc21.json").read_text())[i] if arm=="mpc21" else None
                    if ref:
                        impact.append(dict(id=cid,seed=item["spec"]["seed"],height=ref["height"],
                             mode=ref["mode"],yaw=ref["yaw"],offset_x=ref["offset"][0],offset_y=ref["offset"][1],
                             tilt=ref["tilt"],latency_us=ref["latency_us"]))
    if impact:
        check(len(impact)==200 and len({r["latency_us"] for r in impact})>1,"M4")
        save(out/"m4.tsv",impact)
    if tiers:
        save(out/f"{suite}-slope.tsv",[dict(tier=t,kind=k,arm=a,n=len(g),passed=sum(r[1] for r in g),
                 signed=mean(r[0] for r in g),mae=mean(r[2] for r in g)) for (t,k,a),g in tiers.items()])
    for tier in sorted({c["id"].split("/")[0] for c in plan}):
        ids=[c["id"] for c in plan if c["id"].split("/")[0]==tier]
        for other in ("2a","split","mpc21"):
            pairs=[(data[NAME,k],data[other,k]) for k in ids]
            g=[(x,y) for x,y in pairs if x["passed"]==y["passed"]=="True"]
            z=dict(tier=tier,baseline=other,n=len(pairs),gained=sum(x["passed"]=="True" and y["passed"]=="False" for x,y in pairs),
                   lost=sum(x["passed"]=="False" and y["passed"]=="True" for x,y in pairs),common=len(g))
            for k in ("ball_rms_mm","ball_peak_mm","speed_mae","yaw_mae","stop_mae"):
                for j,tag in enumerate(("candidate","baseline")):
                    z[tag+"_"+k]=mean(float(r[j][k]) for r in g) if g else None
            contrasts.append(z)
    save(out/f"{suite}-pairs.tsv",contrasts)
    for cid in event.values():
        name=cid.replace("/","_")+"-"+NAME+".npz"
        stats=out/"failure-examples"
        stats.mkdir(exist_ok=True)
        shutil.copyfile(src/"failures"/name,stats/(suite+"-"+name))
    if suite=="half":
        before={(r["arm"],r["id"]):r for r in read(d/"public/full.tsv")}
        check_rows=[]
        for arm in ("mpc21", NAME,"2a","split"):
            for label, ids in (("all",plan),("route16",[c for c in plan if standard(c)])):
                pairs=[(before[arm,c["id"]],data[arm,c["id"]]) for c in ids]
                check_rows.append(dict(arm=arm,group=label,n=len(ids),
                    before=sum(x["passed"]=="True" for x,y in pairs),
                    after=sum(y["passed"]=="True" for x,y in pairs),
                    gain=sum(x["passed"]=="False" and y["passed"]=="True" for x,y in pairs),
                    loss=sum(x["passed"]=="True" and y["passed"]=="False" for x,y in pairs)))
        save(out/"half-check.tsv",check_rows)
    for path in list(out.glob(suite+"-*.tsv")):
        if any(s.endswith("\t") for s in path.read_text().splitlines()):
            compress(path,path.with_suffix(".tsv.gz"))
            path.unlink()
    print(suite,len(data),"verified")


def manual(d):
    src,out=d/"driving",d/"archive"
    for name in ("manual","parking","stops","inputs","development"):
        compress(src/(name+".tsv"),out/(name+".tsv.gz"))
    hist=defaultdict(list)
    rows=read(src/"manual.tsv")
    check(len(rows)==352,"驾驶")
    for r in rows:
        hist[r["arm"],r["group"],r["half"]].append(r)
    groups=[]
    for (a,k,h),g in hist.items():
        groups.append(dict(arm=a,group=k,half=h,n=len(g),passed=sum(r["passed"]=="True" for r in g),
                           complete=sum(r["end"]=="time" for r in g),peak_max=max(float(r["peak"]) for r in g),
                           **{j:mean(float(r[j]) for r in g) for j in ("ball","speed","yaw","torque3")}))
    save(out/"drive-groups.tsv",groups)
    dev=read(src/"development.tsv")
    check(len(dev)==386,"候选开发场次")
    fixed={(r["half"],"road/"+r["id"]) for r in unpack(BASE/"tray-flat/pairs.tsv.gz") if r["shared"]=="True"}
    for h in ("False","True"):
        part=[r for r in dev if r["half"]==h]
        cohort=[r for r in part if (h,r["id"]) in fixed]
        check(len(cohort)==30,"固定 30")
        print(h,"fixed30",mean(float(r["rms"]) for r in cohort))
        for group in sorted({r["group"] for r in part}):
            g=[r for r in part if r["group"]==group]
            print(group,sum(r["passed"]=="True" for r in g),len(g))
    check(len(read(src/"parking.tsv"))==144,"驻车")


def verify_archive(d):
    out=d/"archive"
    for suite in ("special","public","blind","half"):
        for group in ("full","shared","impact"):
            path=out/f"{suite}-{group}.tsv.gz"
            check(unpack(path)==read(d/suite/(group+".tsv")),path)
    for path in out.rglob("*.gz"):
        unpack(path)
    for path in out.rglob("*.npz"):
        with np.load(path) as z:
            check(np.isfinite(z["frames"]).all(),path)
    check((out/"timing.tsv").exists(),"时延")
    with (out/"SHA256SUMS").open("x") as f:
        for path in sorted(out.rglob("*")):
            if path.is_file() and path.name!="SHA256SUMS":
                print(digest(path),path.relative_to(out),sep="  ",file=f)


if __name__=="__main__":
    root=Path(sys.argv[1])
    for what in sys.argv[2:]:
        if what=="manual":
            manual(root)
        elif what=="verify":
            verify_archive(root)
        else:
            detailed(root,what)
