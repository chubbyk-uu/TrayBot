"""V2.2 跟手性。固定原版反打时刻和观察窗，按相同指令去重，逐路面保留得失。"""

import argparse
import hashlib
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from drive_audit import validate
from drive_course import limits
from drive_mechanisms import first, response, rounded
from drive_reversals import changes
from drive_run import cases, capture
from drive_suite import WEIGHTS, inputs, trace
from v8_archive import read, save, seal

WIDTHS = (250, 400, 500, 570, 580, 800)
STAGES = ("ref_w", "shape_w", "target_w", "demand_w", "yaw")
COUNTS = ("censored", "eligible", "gained", "lost", "matched", "shape_miss", "target_miss",
          "demand_miss", "car_miss")
MEDIANS = ("shape_target", "target_demand", "demand_car", "car_change",
           "release_rad", "wrong_rad", "overshoot")


def pulses():
    """平地先稳定转向，再反打，最后松开转向但保持油门。两侧共用种子。"""
    for sport in (False, True):
        v, w = limits(sport)
        for j, speed in enumerate((.70, .80*v, v)):
            for i, width in enumerate(WIDTHS):
                for side in (-1, 1):
                    turn = side*.6*w
                    knots = [[0, 0, 0], [500, speed, 0], [4300, speed, -turn],
                             [6200, speed, turn], [6200+width, speed, 0], [9000, 0, 0]]
                    yield dict(id=f"pulse/{int(sport)}/{speed:.2f}/{width}/{side:+d}",
                               group="pulse", sport=sport, kind="flat", lane="flat",
                               source="command", fixed=False, height=830, mode="fixed_mass",
                               deck="learned", challenge={}, seed=2_122_000_000+100*sport+10*j+i,
                               speed=0., tilt=0., seconds=13, knots=knots)


def inner(d, audit, half):
    """控制信号取拍首，车身输出取同一 2 ms 的末值，与第一阶段对齐。"""
    n = 4 if half else 2
    if not np.array_equal(audit["t_us"], np.arange(0, len(d["v"]), n)*2000//n):
        raise ValueError("inner clock")
    k = len(d["v"])//n
    x = {key: a[:k] for key, a in audit.items()}
    x.update({key: a[n-1::n] for key, a in d.items()})
    return x


def timing(x, item, sport):
    """从同一反打起点算各级首次连续 50 ms 过零。失效、未响应和截尾分开记。"""
    k = item["at_ms"]//2
    n = item["window_ms"]//2
    sign = item["direction"]
    last = min(k+n, len(x["v"]))
    r = dict(censored=int(last < k+n), eligible=0)
    for key in STAGES:
        i = first(sign*x[key][k:last] > 0, count=25)
        r[key+"_ms"] = "" if i is None else 2*(i+(key == "yaw"))
    if last <= k:
        return r
    w = slice(k, last)
    r.update(speed=x["v"][k-1], previous_w=x["yaw"][k-1],
             eligible=int(abs(x["v"][k-1]) >= .5 and sign*x["yaw"][k-1] < -.05),
             limited=int(x["limited"][w].any()),
             wrong_rad=.002*np.maximum(0., -sign*x["yaw"][w]).sum(),
             peak_w=np.max(sign*x["yaw"][w]),
             overshoot=max(0., np.max(sign*x["yaw"][w])-np.max(sign*x["raw_w"][w])),
             shift_m=np.hypot(x["x"][last-1]-x["x"][k-1], x["y"][last-1]-x["y"][k-1]),
             peak_mm=1000*np.hypot(x["bx"][w], x["by"][w]).max(),
             low_load_n=np.minimum(x["nl"][w], x["nr"][w]).min())
    # 分清求解器修正、混合后的实际目标，以及目标经限幅整形后的需求。
    j = np.arange(k, last, 5)
    ok = x["qp_status"][j] == 2
    # 对照原车 10 ms 角加速度与变化率余量。两项可能同时不足。
    acc, jerk = (5., 32.) if sport else (1., 4.)
    need = (x["target_w"][j]-x["demand_w"][j-1])/.01
    r.update(qp_abs=np.max(abs(x["qp_delta_w"][j][ok]), initial=0.),
             corr_abs=np.max(abs(x["target_w"][j]-x["shape_w"][j])),
             secondary_abs=np.max(abs(x["demand_w"][j]-x["target_w"][j])),
             yaw_accel_max=np.max(abs(x["yaw_accel"][j])), outer_ticks=len(j),
             need_accel=int(np.sum(abs(need) > acc+1e-7)),
             need_jerk=int(np.sum(abs(need-x["yaw_accel"][j-1]) > .01*jerk+1e-7)))
    # 只对真正松杆且保持 500 ms 的动作统计残余转向，排除下一次反打。
    if not r["censored"] and last+250 <= len(x["v"]) and not x["raw_w"][last:last+250].any():
        post = sign*x["yaw"][last:last+250]
        r.update(release_w=sign*x["yaw"][last-1], release_rad=.002*abs(post).sum(),
                 release_old_rad=.002*np.maximum(-post, 0.).sum())
    return r


def median(rows, field):
    values = [r[field] for r in rows if r.get(field, "") != ""]
    return np.median(values) if values else ""


def grouped(rows, keys):
    groups = defaultdict(list)
    for r in rows:
        groups[tuple(r[k] for k in keys)].append(r)
    for tag, bundle in sorted(groups.items()):
        yield dict(zip(keys, tag)), bundle


def summaries(events):
    """先在同一输入、同一时刻内对路面等权，再对不同输入时刻等权。"""
    by_input, totals = [], []
    keys = ("mask", "dt", "sport", "group", "width")
    for tag, rows in grouped(events, keys+("sha256", "at_ms")):
        r = dict(tag, roads=len(rows))
        for stage in STAGES:
            name = stage+"_ms"
            r[stage+"_rate"] = np.mean([x[name] != "" for x in rows])
        for flag in COUNTS:
            r[flag] = sum(x[flag] for x in rows)
        for name in MEDIANS:
            r[name] = median(rows, name)
        by_input.append(r)
    for tag, rows in grouped(by_input, keys):
        r = dict(tag, inputs=len(rows))
        for name in ("roads", *COUNTS):
            r[name] = sum(x[name] for x in rows)
        for stage in STAGES:
            name = stage+"_rate"
            r[name] = np.mean([x[name] for x in rows])
        for name in MEDIANS:
            r[name] = median(rows, name)
        totals.append(rounded(r))
    return list(map(rounded, by_input)), totals


def compare(item, base, now, sport):
    r = timing(now, item, sport)
    old = item["yaw_ms"]
    new = r["yaw_ms"]
    matched = r["eligible"] and old != "" and new != "" and not r["censored"]
    r.update(gained=int(r["eligible"] and old == "" and new != "" and not r["censored"]),
             lost=int(old != "" and new == ""), matched=int(matched),
             car_change=new-old if matched else "")
    # 仅定位哪一级第一次未换向，不能将连续限幅的历史作用都归因于本拍。
    missed = next((key for key in STAGES[1:] if r[key+"_ms"] == ""), None)
    for stage, key in zip(("shape", "target", "demand", "car"), STAGES[1:]):
        r[stage+"_miss"] = int(missed == key and not r["censored"])
    for name, a, b in (("shape_target", "shape_w_ms", "target_w_ms"),
                       ("target_demand", "target_w_ms", "demand_w_ms"),
                       ("demand_car", "demand_w_ms", "yaw_ms")):
        r[name] = r[b]-r[a] if r[a] != "" and r[b] != "" else ""
    k = item["at_ms"]//2
    end = min(k+item["window_ms"]//2, len(now["v"]))
    if end > k:
        r["path_gap_m"] = np.hypot(now["x"][k:end]-base["x"][k:end],
                                   now["y"][k:end]-base["y"][k:end]).max()
    return r


def one(s, half, masks, archive):
    cmd, duration = inputs(s)
    sha = hashlib.sha256(cmd.astype("<f8")).hexdigest()
    if s["group"] != "pulse" and (sha != s["command_sha256"] or duration != s["duration_us"]):
        raise ValueError("wrong input " + s["id"])
    scores, responses, events = [], [], []
    for mask in masks:
        end, d, a = trace(s, half, False, audit=True, v22=mask)
        x = inner(d, a, half)
        dt = .5 if half else 1.
        tag = dict(mask=mask, dt=dt, sport=int(s["sport"]), group=s["group"], id=s["id"],
                   seed=s["seed"], sha256=sha)
        if mask == 0:
            if s["group"] != "pulse":
                validate(dict(archive[s["id"], str(dt)], name=s["id"]), end, d)
            base = x
            turns = [r for r in changes(x, s["sport"]) if r["moving"] and r["turning"]]
            if s["group"] == "pulse" and len(turns) != 1:
                raise ValueError("pulse entry " + s["id"])
        else:
            n = min(len(x["v"]), len(base["v"]))
            for key in ("raw_v", "raw_w", "ref_v", "ref_w"):
                if not np.array_equal(x[key][:n], base[key][:n]):
                    raise ValueError("changed input or common reference " + key)
        scores.append(dict(tag, **capture(d, end, False, half)))
        if s["group"] == "response":
            # 阶跃表沿用过零含等号及原 50 ms 判据。
            row = response(x) if len(x["v"]) >= 4000 else {}
            responses.append(rounded(dict(tag, end=end, **row)))
        for item in turns:
            width = item["window_ms"] if s["group"] == "pulse" else 0
            events.append(rounded(dict(tag, width=width, at_ms=item["at_ms"],
                                       direction=item["direction"], window_ms=item["window_ms"],
                                       **compare(item, base, x, s["sport"]))))
    return scores, responses, events


def run(out, masks, workers, quick=False):
    masks = list(dict.fromkeys([0, *masks]))
    specs = [s for s in cases() if s["group"] == "response" or
             (s["group"] == "motion" and
              (not quick or s["lane"] in ("center", "flat", "slope")))]
    specs.extend(pulses())
    archive = {(r["id"], r["dt"]): r for r in read(WEIGHTS/"scores.tsv.gz")
               if r["arm"] == "mpc21" and r["fixed"] == "0"}
    out.mkdir(parents=True)
    scores, responses, events = [], [], []
    jobs = [(s, half) for s in specs for half in (False, True)]
    with ThreadPoolExecutor(workers) as pool:
        for vs, rs, es in pool.map(lambda pair: one(*pair, masks, archive), jobs):
            scores.extend(vs)
            responses.extend(rs)
            events.extend(es)
    distinct, totals = summaries(events)
    save(out/"scores.tsv.gz", scores)
    save(out/"response.tsv", responses)
    save(out/"reversals.tsv.gz", events)
    save(out/"inputs.tsv.gz", distinct)
    save(out/"summary.tsv", totals)
    seal(out)
    print(len(scores), "replays", len(events), "reversals", len(distinct), "input events")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--workers", type=int, default=16)
    p.add_argument("--masks", type=int, nargs="+", default=[0])
    p.add_argument("--quick", action="store_true")
    args = p.parse_args()
    run(args.out, args.masks, args.workers, args.quick)
