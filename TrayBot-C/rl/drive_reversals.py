"""连续修线时的反打时序。只在实速已向原方向转动时计入跟手分析。"""

import argparse
from pathlib import Path

import numpy as np

from drive_audit import load
from drive_match import actions
from drive_mechanisms import first, rounded
from v8_archive import read, save


def changes(d, sport):
    cmd = np.column_stack((d["raw_v"][::5],d["raw_w"][::5]))
    turns = np.flatnonzero(actions(cmd,sport)["reverse"])*5
    n = len(d["yaw"])
    for k in turns:
        direction = np.sign(d["raw_w"][k])
        # Stop attribution at the next steering release or reversal, even if
        # the previous response is still in progress. Max wait 1.5 s.
        end = min(k+750,n)
        off = first(direction*d["raw_w"][k:end] <= 0.)
        end = end if off is None else k+off
        obj = dict(at_ms=k*2, window_ms=(end-k)*2, direction=direction,
                   v=d["v"][k-1], yaw=d["yaw"][k-1],
                   moving=int(abs(d["v"][k-1]) >= .5),
                   turning=int(d["yaw"][k-1]*direction < -.05),
                   limited=int(np.any(d["limited"][k:end])))
        for col in ["ref_w","shape_w","demand_w","yaw"]:
            a = first(direction*d[col][k:end] > 0, count=25)
            obj[col+"_ms"] = "" if a is None else 2*(a+(col == "yaw"))
        yield obj


def run(root, out):
    events = []
    for r in read(root/"verified.tsv.gz"):
        if r["fixed"] != "0" or r["arm"] != "mpc21":
            continue
        d = load(root,r)
        for item in changes(d,int(r["sport"])):
            events.append(rounded(dict(name=r["name"],id=r["id"],group=r["group"],
                                       sport=r["sport"],dt=r["dt"],**item)))
    save(out/"reversals.tsv.gz",events)
    print(len(events),"countersteers")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("out",type=Path)
    a = p.parse_args()
    run(a.root,a.out)
