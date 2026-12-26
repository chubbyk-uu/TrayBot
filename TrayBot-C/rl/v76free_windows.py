"""拆解固定 30 场的球距平方误差。使用共同有效窗口，保留所有失败项。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from v76free_eval import actors
from v76pure_eval import save
from v76pure_report import read
from v76tray_eval import cases, simulate
from v76tray_park import BASE


def compare(job):
    case, models, half = job
    traces = {}
    for tag, (w,t,ref) in models.items():
        score, x = simulate(w, t, half, case, audit=True)
        expected = ref[str(half),case[0]]
        assert float(expected["rms"]) == score["ball_rms_mm"]
        assert str(score["pass"]) == expected["passed"]
        traces[tag] = x
    size = min(map(len,traces.values()))
    rows = []
    for tag, x in traces.items():
        for start, stop in ((0,2),(2,4.5),(4.5,7),(7,11),(11,15),(15,16)):
            z = x[int(1000*(1+half)*start):min(size,int(1000*(1+half)*stop))]
            r2 = (z[:,2:4] * 1000)**2
            rows.append(dict(half=half, arm=tag,id=case[0],start=start,stop=stop,
                samples=len(z),x2=r2[:,0].sum(),y2=r2[:,1].sum(),tray_sat=z[:,32].sum(),
                wheel_sat=z[:,31].sum()))
    return rows


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    p.add_argument("models",nargs="+",help="name=archive")
    args=p.parse_args()
    models={}
    for tag, folder in (s.split("=",1) for s in args.models):
        path=Path(folder)
        models[tag]=(*actors(path,"ema",(path/"chassis-ema.npy").exists()),
            {(r["half"],r["id"]):r for r in read(path/"scores.tsv.gz") if r["arm"]=="ema"})
    fixed={(r["half"],"road/"+r["id"]) for r in read(BASE/"pairs.tsv.gz") if r["shared"]=="True"}
    jobs=[(c,models,h) for c in cases() for h in (False,True) if (str(h),c[0]) in fixed]
    assert len(jobs)==60
    with ThreadPoolExecutor(16) as pool:
        data=[r for sub in pool.map(compare,jobs) for r in sub]
    save(args.out,data)
    for h in (False,True):
        for tag in models:
            for start in (0,2,4.5,7,11,15):
                g=[r for r in data if r["half"]==h and r["arm"]==tag and r["start"]==start]
                n=sum(r["samples"] for r in g)
                print(h,tag,start,round(np.sqrt(sum(r["x2"]+r["y2"] for r in g)/max(1,n)),2),
                      int(sum(r["tray_sat"] for r in g)))
