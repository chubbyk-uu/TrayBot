"""旁路复核 V2.1 横向预测、提前量和短反打。保持原始评分和闭环。"""

import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from drive_audit import baseline, validate
from drive_mechanisms import world
from drive_run import cases
from drive_suite import trace
from v8_archive import read, save, seal


def selected(r):
    if r["arm"] != "mpc21" or r["fixed"] != "0":
        return False
    return (r["group"] in ("switch", "flat", "record", "record-flat")
            or r["id"].startswith(("motion/center/", "motion/flat/"))
            or (r["group"] == "roll" and r["sport"] == "1"))


def record(root, s, r):
    half = r["dt"] == "0.5"
    end, d, a = trace(s, half, False, audit=True)
    validate(r, end, d)
    dt = .5 if half else 1.
    if not np.array_equal(a["t_us"], np.arange(0, len(d["by"]), int(2/dt)) * (1000*dt)):
        raise ValueError("inner clock " + r["name"])
    data = {k: a[k][::5] for k in (
        "ir_ok meas_by est_vy mpc_vy est_w est_v bank gx est_pitch fast lateral spin "
        "qp_status qp_sample qp_near_y roll_impact qp_blend profile_v axle_v desired_pitch").split()}
    for k in ("target_p", "target_r", "demand_w"):
        data[k] = d[k][::20 if half else 10]
    data["by"] = d["by"]
    np.savez(root / (r["name"]+".npz"), **data)
    return r


def replay(root, workers=18):
    root.mkdir()
    jobs = [(s, r) for s, r in baseline() if selected(r)]
    verified = []
    # 长实录单局内存较大。
    for long in (True, False):
        subset = [j for j in jobs if (j[0]["duration_us"] > 60_000_000) == long]
        with ThreadPoolExecutor(min(3, workers) if long else workers) as pool:
            verified.extend(pool.map(lambda j: record(root, *j), subset))
    save(root/"verified.tsv.gz", sorted(verified, key=lambda r: r["name"]))
    print(len(verified), "score matches")


def events(y, dt):
    """单侧越线，回到该侧 70 mm 内后重新计数。y 从物理步末开始。"""
    high = y > .100
    rises = np.flatnonzero(high & ~np.r_[False, high[:-1]])
    last = -1
    for i in rises:
        if last < 0 or np.any(y[last:i] <= .070):
            yield (i+1)*dt
            last = i


def match(y, dt, mask, repeat):
    """只在连续第 repeat 拍发一次。事后按同侧先后顺序匹配，保留漏报和截尾。"""
    crossed = list(events(y, dt))
    start = np.flatnonzero(mask & ~np.r_[False, mask[:-1]])
    times = [10*(i+repeat-1) for i in start if i+repeat <= len(mask) and mask[i:i+repeat].all()]
    for t in times:
        while crossed and crossed[0] <= t:
            yield dict(alert_ms="", crossing_ms=crossed.pop(0), status="miss", lead_ms="")
        if crossed and crossed[0] <= t+200:
            hit = crossed.pop(0)
            yield dict(alert_ms=t, crossing_ms=hit, status="hit", lead_ms=hit-t)
        else:
            status = "censored" if t+200 > len(y)*dt else "unmatched"
            yield dict(alert_ms=t, crossing_ms="", status=status, lead_ms="")
    for t in crossed:
        yield dict(alert_ms="", crossing_ms=t, status="miss", lead_ms="")


def lookahead(y, v, relative, h):
    """三条匀速或有限支点位移外推。h 以秒计。"""
    shift = (v-relative) * (-.120*np.expm1(-h/.120))
    return dict(relative=y+h*relative, fused=y+h*v, decay=y+h*relative+shift)


def phase(bank, rate, v):
    """反向再倾只看过去 150 ms 内是否有反向超过 0.01 rad 的车身横滚。"""
    opposite = np.zeros(len(bank), dtype=bool)
    for k in range(1, 16):
        opposite[k:] |= (bank[k:]*bank[:-k] < 0) & (abs(bank[:-k]) > .01)
    return np.select([abs(rate) <= .3, bank*rate < 0, opposite],
                     [np.where(abs(v) > .2, "ball", "quiet"), "return", "reverse"], "out")


def errors(a, n, meta):
    # j 拍求解的预测在 j+1 拍到达，首步对齐 (j+1)*10 ms 的物理步末。
    y, v, comp = a["meas_by"], a["est_vy"], a["mpc_vy"]
    p = phase(a["bank"], rate(a), v)
    i = np.flatnonzero(a["qp_status"][1:] == 2)
    if not np.array_equal(a["qp_sample"][i+1], i*10000):
        raise ValueError("unexpected solution age " + meta["name"])
    for ms in (10, 50, 100, 150):
        h = ms*.001
        if ms == 10:
            j = i
            qp = a["qp_near_y"][j+1]
            pred = dict(native=qp, restored=qp+h*(v[j]-comp[j]))
        else:
            j = np.arange(max(0, (len(a["by"])//n)+1-ms//10))
            pred = lookahead(y[j], v[j], comp[j], h)
        actual = a["by"][(j+ms//10)*n-1]
        for part in ("out", "return", "reverse", "ball", "quiet"):
            keep = (p[j] == part) & (a["ir_ok"][j] > 0)
            if not keep.any():
                continue
            row = dict(meta, phase=part, ms=ms, ticks=int(keep.sum()))
            active = keep & (abs(actual-y[j]) >= .005)
            row["moves"] = int(active.sum())
            for key, value in pred.items():
                row[key] = float(np.mean(abs(value[keep]-actual[keep]))*1000)
                row[key+"_wrong"] = int(np.sum((value[active]-y[j[active]]) *
                                               (actual[active]-y[j[active]]) <= 0))
            yield row


def rate(a):
    return a["gx"] + a["est_w"]*np.tan(np.clip(a["est_pitch"], -np.deg2rad(85), np.deg2rad(85)))


def targets(a):
    """同拍只移除 lead 的代数结果。修正是从水平系目标反推的已限幅输出。"""
    wp, wr = world(a["bank"], a["est_pitch"], a["target_p"], a["target_r"])
    lead = 1.25*np.clip(rate(a), -1, 1)*np.minimum(1., a["roll_impact"]/.7)*a["fast"]
    fy = -9.81*np.tan(wr)/np.cos(wp)
    no_lead = np.arctan2(-(fy-lead)*np.cos(wp), 9.81)
    w, lean, speed = a["demand_w"], a["desired_pitch"], a["profile_v"]
    h = .615  # D250, 830 mm, hO - r
    turn = (2*h*np.diff(lean, prepend=0)/.01 - (speed-a["axle_v"]))*w
    turn += h*lean*np.diff(w, prepend=0)/.01
    lat = a["lateral"]*np.clip(a["est_v"]*(a["est_w"]-w), -2.3, 2.3)
    corr = (fy-lead-lat*np.where(a["spin"], .4, .6)-speed*w-turn)/9.81
    return wr, no_lead, lead, corr


def braking(a, meta, wr, alt, lead, corr):
    # 只看横向外滚。重力沿 -sin(world roll) 方向，不能据此推断净加速度。
    y, v = a["meas_by"], a["est_vy"]
    mask = ((a["ir_ok"] > 0) & (a["fast"] > 0) & (abs(v) >= .20) &
            (abs(y) >= .005) & (abs(y) < .100) & (y*v > 0))
    full = (a["qp_status"] == 2) & (a["qp_blend"] == 1)
    bound = full & (abs(abs(corr)-.16) < 1e-6)
    weaken = mask & (lead*v > 0)
    return dict(meta, active=int(mask.sum()), weaken=int(weaken.sum()),
                reinforce=int((mask & (lead*v < 0)).sum()),
                flip=int((mask & (wr*v < 0) & (alt*v > 0)).sum()),
                cap=int((mask & bound).sum()), cap_weaken=int((weaken & bound).sum()))


def detail(a, n, meta, wr, alt, lead, corr):
    y = a["meas_by"]
    for j in range(400, min(521, len(y)-15)):
        yield dict(meta, ms=j*10, estimated_mm=y[j]*1000, est_vy=a["est_vy"][j],
                   mpc_vy=a["mpc_vy"][j], linear150_mm=(y[j]+.15*a["est_vy"][j])*1000,
                   actual150_mm=a["by"][(j+15)*n-1]*1000, qp_status=a["qp_status"][j],
                   blend=a["qp_blend"][j], fast=a["fast"][j], lead=lead[j], corr_rad=corr[j],
                   world_deg=np.rad2deg(wr[j]), no_lead_deg=np.rad2deg(alt[j]))


def reversals():
    specs = cases()
    for r in read(Path("reference/drive-mechanisms/reversals.tsv.gz")):
        if r["group"] == "motion" and r["sport"] == "0" and r["moving"] == r["turning"] == "1":
            i = int(r["name"].split("-")[1])
            assert r["id"] == specs[i]["id"]
            yield dict(r, command=specs[i]["command_sha256"],
                       missed=int(bool(r["shape_w_ms"]) and not r["demand_w_ms"]))


def summary(rows):
    keys = ("group", "dt", "ms", "phase")
    fields = ("native", "restored", "relative", "fused", "decay")
    groups = defaultdict(list)
    for r in rows:
        groups[tuple(r[k] for k in keys)].append(r)
    for tag, bundle in sorted(groups.items()):
        row = dict(zip(keys, tag), cases=len(bundle))
        for k in fields:
            row[k] = np.mean([r[k] for r in bundle]) if k in bundle[0] else ""
            wrong = k+"_wrong"
            row[wrong] = sum(r[wrong] for r in bundle) if wrong in bundle[0] else ""
        for k in ("moves", "ticks"):
            row[k] = sum(r[k] for r in bundle)
        yield row



def alert_counts(rows):
    groups = defaultdict(list)
    for row in rows:
        key = tuple(row[k] for k in ("group", "dt", "rule", "repeat"))
        groups[key].append(row)
    for (group, dt, rule, repeat), batch in sorted(groups.items()):
        lead = [r["lead_ms"] for r in batch if r["status"] == "hit"]
        yield dict(group=group, dt=dt, rule=rule, repeat=repeat,
                   events=len(lead)+sum(r["status"] == "miss" for r in batch),
                   hit=len(lead), early50=sum(x >= 50 for x in lead),
                   early100=sum(x >= 100 for x in lead), median_ms=np.median(lead) if lead else "",
                   unmatched=sum(r["status"] == "unmatched" for r in batch),
                   censored=sum(r["status"] == "censored" for r in batch))


def analyze(root, out):
    rows = read(root/"verified.tsv.gz")
    if len(rows) != 636:
        raise ValueError("incomplete replay")
    out.mkdir()
    metrics, alerts, examples, brake = [], [], [], []
    for r in rows:
        meta = {k:r[k] for k in ("name", "id", "group", "dt")}
        dt = float(r["dt"])
        n = int(10/dt)
        with np.load(root/(r["name"]+".npz"), allow_pickle=False) as f:
            a = dict(f)
        metrics.extend(errors(a, n, meta))
        target = targets(a)
        brake.append(braking(a, meta, *target))
        if r["name"].startswith(("main-0557-", "main-0560-")):
            examples.extend(detail(a, n, meta, *target))
        y = a["meas_by"]
        for rule, pred in lookahead(y, a["est_vy"], a["mpc_vy"], .15).items():
            for sign in (-1, 1):
                mask = (a["ir_ok"] > 0) & (sign*y < .1) & (sign*pred >= .1)
                for repeat in (1, 2):
                    for event in match(sign*a["by"], dt, mask, repeat):
                        alerts.append(dict(meta, rule=rule, sign=sign, repeat=repeat, **event))
    save(out/"errors.tsv.gz", metrics)
    save(out/"summary.tsv", list(summary(metrics)))
    save(out/"alerts.tsv.gz", alerts)
    save(out/"counts.tsv", list(alert_counts(alerts)))
    save(out/"examples.tsv.gz", examples)
    save(out/"braking.tsv.gz", brake)
    save(out/"reversals.tsv.gz", list(reversals()))
    save(out/"verified.tsv.gz", rows)
    seal(out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--workers", type=int, default=18)
    args = parser.parse_args()
    replay(args.root, args.workers)
    analyze(args.root, args.out)
