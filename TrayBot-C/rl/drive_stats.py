"""每个动作族单独报告，保留早停，对共同存活窗口等场次加权。"""

import argparse
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from drive_detail import HZ, data
from drive_run import cases
from drive_support import motion
from v8_archive import read, save


def grouped(rows, *keys):
    groups = defaultdict(list)
    for r in rows:
        groups[tuple(r[k] for k in keys)].append(r)
    return groups


def table(root):
    specs = {s["id"]:s for s in cases()}
    detail = {r["key"]:r for r in read(root/"detail.tsv.gz")}
    result = []
    for r in read(root/"scores.tsv.gz"):
        s = specs[r["id"]]
        family = s["group"]
        if family == "motion":
            family += "/"+s["lane"]
        elif family == "roll":
            family += "/"+s["kind"]
        elif family == "edge":
            family += "/"+str(s["spawn"])
        elif family == "stress":
            family += "/"+str(s["spawn"])
        r.update(detail[r["key"]])
        r.update(family=family, move=s.get("task"), mm=s.get("mm"), sport=int(r["sport"]),
                 fixed=int(r["fixed"]), side=s.get("side"), dt=float(r["dt"]))
        r["live"] = r["end"] == "time"
        r["line"] = r["live"] and float(r["peak_mm"]) <= 100
        result.append(r)
    return result


def stats(a):
    def mean(k):
        return round(float(np.mean([float(x[k]) for x in a])), 5)
    ends = Counter(x["end"] for x in a)
    fixed = a[0]["fixed"]
    return dict(n=len(a), time=ends["time"], rim=ends["rim"], tilt=ends["tilt"], ground=ends["ground"],
                off_map=ends["off_map"], other=sum(n for e,n in ends.items() if e not in
                    ("time","rim","tilt","ground","off_map")),
                within_100="" if fixed else sum(x["line"] for x in a),
                all_metrics="" if fixed else sum(not x["issues"] for x in a),
                common_s=mean("common_s"), common_v_mae=mean("common_v_mae"),
                common_w_mae=mean("common_w_mae"), common_travel=mean("common_travel_m"),
                common_rms="" if fixed else mean("common_ball_mm"),
                common_peak="" if fixed else mean("common_peak_mm"),
                roll_clip=sum(float(x["roll_sat_ms"])>0 for x in a),
                pitch_clip=sum(float(x["pitch_sat_ms"])>0 for x in a))


def passages(d, s, key):
    """Disjoint first passages. An axle crossing can include an airborne wheel."""
    x = .5*(d["xl"]+d["xr"])
    gap = s["length"]/s["cycles"]
    edges = s["start"] + gap*np.arange(s["cycles"]+1)
    idx = np.searchsorted(np.maximum.accumulate(x), edges).tolist()
    m = motion(d)
    radius = 1000*np.hypot(d["bx"], d["by"])
    direct = ((abs(d["hl"]) >= .001) & (d["nl"]>0)) | ((abs(d["hr"]) >= .001) & (d["nr"]>0))
    air = (d["nl"]>0) ^ (d["nr"]>0)
    idx.append(min(len(x),idx[-1]+HZ))
    for i,(a,b) in enumerate(zip(idx,idx[1:])):
        if a>=b:
            continue
        z = slice(a,b)
        j = a + int(np.argmax(radius[z]))
        # A fall can leave fewer than two future samples for the centered derivative.
        rates = slice(a, max(a, min(b, len(x)-2)))
        measured = rates.stop > a
        yield dict(key=key, section=i+1 if i<s["cycles"] else "after",
                   enter_ms=(a+1)*5, span_ms=(b-a)*5, entry_by_mm=m["by"][a],
                   entry_vy_mm_s=m["by_rate"][a] if measured else "", entry_v=d["v"][a],
                   high_diff_mm=abs(m["height"][z]).max(),
                   contact_ms=5*np.count_nonzero(direct[z] & (abs(m["height"][z])>=2)),
                   one_air_ms=5*air[z].sum(), roll_rate_deg_s=abs(m["roll_rate"][rates]).max() if measured else "",
                   vy_max_mm_s=abs(m["by_rate"][rates]).max() if measured else "", peak_ms=(j+1)*5,
                   peak_mm=radius[j], by_mm=m["by"][j])


def main(root):
    rows = table(root)
    specs = {s["id"]:s for s in cases()}
    segments = []
    for r in rows:
        if r["group"] == "roll":
            segments.extend(passages(data(root,r["key"]),specs[r["id"]],r["key"]))
    save(root/"sections.tsv.gz",segments)
    summary = []
    for level in ("group","family"):
        for (name,dt,fixed,sport,arm),a in sorted(grouped(rows,level,"dt","fixed","sport","arm").items()):
            if level == "family" and name == a[0]["group"]:
                continue
            summary.append(dict(family=name, dt=dt, fixed=fixed, sport=sport, arm=arm, **stats(a)))
    save(root/"summary.tsv",summary)
    paired = []
    for (name,dt,fixed),group in grouped(rows,"group","dt","fixed").items():
        for _,trio in grouped(group,"id").items():
            ref = next(r for r in trio if r["arm"]=="mpc21")
            for r in trio:
                if r is ref:
                    continue
                paired.append(dict(id=r["id"], arm=r["arm"], dt=dt, fixed=fixed,
                                   survival=int(r["live"])-int(ref["live"]),
                                   line="" if fixed else int(r["line"])-int(ref["line"]),
                                   strict="" if fixed else int(not r["issues"])-int(not ref["issues"]),
                                   **{k:round(float(r[k])-float(ref[k]),6) for k in
                                      ("common_v_mae","common_w_mae","common_ball_mm","common_travel_m")}))
    save(root/"vs_mpc.tsv.gz",paired)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    main(p.parse_args().root)
