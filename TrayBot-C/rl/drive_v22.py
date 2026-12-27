"""V2.2 手柄仿真。逐场重放原版核分后与独立试验配对，不写完整轨迹。"""

import argparse
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from drive_audit import baseline, validate
from drive_detail import lane, terrain
from drive_mechanisms import response, rounded, world
from drive_reversals import changes
from drive_run import capture
from drive_suite import trace
from v8_archive import save

SUITES = ("quick", "full", "roll", "switch", "record", "stress", "response")


def quick(s):
    g = s["group"]
    if g in ("flat", "slope", "cross", "straight"):
        return int(s["pair"].split("-")[1]) in (1, 2)
    if g == "motion":
        return s["lane"] == "center"
    if g == "switch":
        return s["task"] == "center" and s["station_order"][0] in (2, 3)
    if g == "roll":
        mm = {"alternate_step": 10, "alternate_pit": 10, "bank_flip": 5}
        return s["mm"] == mm.get(s["kind"]) and s["length"]/s["cycles"] == .38
    return g == "response"


def selected(s, suites):
    g = s["group"]
    if "full" in suites or ("quick" in suites and quick(s)):
        return True
    if g == "response":
        return "response" in suites
    if g == "roll":
        return s["sport"] and ("roll" in suites or "stress" in suites)
    if g in ("record", "record-flat"):
        return "record" in suites or "stress" in suites
    return g == "switch" and ("switch" in suites or "stress" in suites)


def jobs(suites, ids):
    rows = [(s, r) for s, r in baseline() if r["arm"] == "mpc21" and r["fixed"] == "0"
            and (s["id"] in ids if ids else selected(s, suites))]
    counts = Counter((s["id"], r["dt"]) for s, r in rows)
    want = set(ids) if ids else {s["id"] for s, _ in rows}
    if not want or counts != Counter((k, dt) for k in want for dt in ("1.0", "0.5")):
        raise ValueError("missing, duplicate or unknown cases")
    return rows


def control(d, a, hz):
    # QP status is sampled on the 10 ms exchange clock. Missing includes
    # intentional fallback during blind/protected intervals, not timeouts.
    q = a["qp_status"][::5].astype(int)
    statuses = ("off", "waiting", "solved", "missing", "timeout", "infeasible", "invalid", "stale")
    out = dict(zip(statuses, np.bincount(q, minlength=8), strict=True))
    out["qp_ticks"] = len(q)
    # Keep the exact fallback clocks apart from invalid / late solves.
    out["fallback_ticks"] = np.sum(q != 2)
    out["failed_ticks"] = np.sum(q >= 4)
    out["blind_ticks"] = np.sum(a["ir_ok"][::5] == 0)
    for name in ("limited", "guarded", "degraded", "braking", "steering", "lateral", "spin",
                 "unloading", "load_response", "wheel_fast", "fast", "recoil", "load_mismatch",
                 "spin_yaw", "edge_ball", "edge_p", "edge_r", "edge_speed"):
        out[name+"_ms"] = 2*np.count_nonzero(a[name] > 0)
    for key in ("qp_delta_w", "target_w", "yaw_accel", "qp_delta_r", "corr_r", "qp_iterations"):
        out[key+"_max"] = np.max(abs(a[key]))
    ix = slice(None, None, hz//500)
    for src in ("target", "goal"):
        _, roll = world(a["bank"], a["est_pitch"], d[src+"_p"][ix], d[src+"_r"][ix])
        out[src+"_world_r_deg"] = np.degrees(abs(roll).max())
        out[src+"_r_deg"] = np.degrees(abs(d[src+"_r"]).max())
    out["actual_world_r_deg"] = np.degrees(abs(d["wr"]).max())
    # roll_deg is body roll. Measure joint overshoot separately from the goal.
    out["goal_p_deg"] = np.degrees(abs(d["goal_p"]).max())
    out["joint_r_deg"] = np.degrees(abs(d["gr"]).max())
    out["joint_p_deg"] = np.degrees(abs(d["gp"]).max())
    out["by_max_mm"] = 1000*abs(d["by"]).max()
    out["by_speed_mps"] = abs(d["by"][hz//50:]-d["by"][:-hz//50]).max(initial=0.)*50
    out["over100_ms"] = np.sum(np.hypot(d["bx"], d["by"]) > .1)*1000/hz
    for k in ("roll", "p"):
        t = d["tau_"+k]
        out[k+"_tau_rms"] = np.sqrt(np.mean(t*t))
        out[k+"_slew_rms"] = np.sqrt(np.mean(np.diff(t[hz//1000-1::hz//1000])**2))
    return out


def lane_sequence(y, hz):
    names = []
    for v in y[::hz//10]:
        current = lane(v)
        if not names or current != names[-1]:
            names.append(current)
    return "/".join(names)


def route(s, d, hz):
    hit, diff, flip = terrain(d)
    j = np.flatnonzero(hit)
    out = dict(entry_s=(j[0]+1)/hz if j.size else "", entry_v=d["v"][j[0]] if j.size else "",
               contact_ms=hit.sum()*1000/hz, flips=len(flip), high_mm=abs(diff).max()*1000,
               one_air_ms=np.sum((d["nl"]>0) ^ (d["nr"]>0))*1000/hz)
    if s["group"] == "roll":
        direct = ((abs(d["hl"]) >= .001) & (d["nl"]>0)) | ((abs(d["hr"]) >= .001) & (d["nr"]>0))
        x = (d["xl"]+d["xr"])*.5
        index = np.floor((x-s["start"])*s["cycles"]/s["length"])
        crossed = direct & (abs(diff) >= .002) & (index >= 0) & (index < s["cycles"])
        out["reached"] = len(np.unique(index[crossed]))
        k = np.flatnonzero(x >= s["start"]+s["length"])
        if len(k):
            sl = slice(k[0], k[0]+hz)
            out["exit_peak_mm"] = 1000*np.hypot(d["bx"][sl], d["by"][sl]).max()
    if s["kind"] == "arena":
        out["lane_sequence"] = lane_sequence(d["y"], hz)
    return out


def reversals(inner, sport):
    """从同一次反打开始积分，不让后续反打或收杆替它完成转向。"""
    for event in changes(inner, sport):
        k, count = event["at_ms"]//2, event["window_ms"]//2
        focus = slice(k, k+count)
        yaw = inner["yaw"][focus]*event["direction"]
        peak = abs(inner["raw_w"][focus]).max()
        # Integrate only motion in the old direction. Overshoot is relative
        # to the maximum commanded rate during this particular reversal.
        yield dict(event, wrong_deg=np.degrees(np.maximum(-yaw, 0).sum()/500),
                   overshoot_radps=max(0., yaw.max()-peak), command_radps=peak,
                   peak_mm=1000*np.hypot(inner["bx"][focus], inner["by"][focus]).max())


COMMON = ("x", "y", "v", "yaw", "raw_v", "raw_w", "ref_v", "ref_w", "bx", "by")


def common(base, other, hz, arena=False):
    n = min(len(base["v"]), len(other["v"]))
    if not all(np.array_equal(base[k][:n], other[k][:n]) for k in ("raw_v", "raw_w")):
        raise ValueError("driver mismatch")
    gap = np.hypot(base["x"][:n]-other["x"][:n], base["y"][:n]-other["y"][:n])
    out = dict(common_s=n/hz, gap_end_m=gap[-1], gap_max_m=gap.max())
    k = np.flatnonzero(gap > .25)
    out["first_gap_25cm_s"] = (k[0]+1)/hz if k.size else ""
    for prefix, d in (("base_", base), ("trial_", other)):
        radius = 1000*np.hypot(d["bx"][:n], d["by"][:n])
        out[prefix+"ball_mm"] = np.sqrt(np.mean(radius**2))
        out[prefix+"peak_mm"] = radius.max()
        out[prefix+"travel_m"] = abs(d["v"][:n]).sum()/hz
        if arena:
            out[prefix+"lanes"] = lane_sequence(d["y"][:n], hz)
        for k, axis in (("v", "v"), ("yaw", "w")):
            for src in ("raw", "ref"):
                field = src+"_"+axis
                out[prefix+field+"_mae"] = abs(d[k][:n]-base[field][:n]).mean()
    return out


def verdict(row):
    alive = int(row["end"] == "time")
    return dict(live=alive, line=alive*int(row["peak_mm"] <= 100), strict=int(not row["issues"]))


def pair(base, trial):
    out = dict(base_end=base["end"], trial_end=trial["end"],
               base_issues=base["issues"], trial_issues=trial["issues"])
    for k in ("live", "line", "strict"):
        out[k] = trial[k]-base[k]
        out["both_"+k] = trial[k]*base[k]
    for k in ("seconds", "peak_mm", "rms_mm", "raw_v_mae", "raw_w_mae", "ref_v_mae", "ref_w_mae",
              "wheel_sat_ms", "roll_sat_ms", "pitch_sat_ms", "fast_ms", "limited_ms", "one_air_ms",
              "contact_ms", "roll_tau", "pitch_tau", "by_max_mm", "target_world_r_deg"):
        out["delta_"+k] = trial[k]-base[k]
    for k in ("entry_v", "entry_s", "exit_peak_mm", "reached"):
        if base.get(k, "") != "" and trial.get(k, "") != "":
            out["delta_"+k] = trial[k]-base[k]
    return out


def evaluate(job, arms):
    s, ref = job
    half = ref["dt"] == "0.5"
    hz = 2000 if half else 1000
    tables = defaultdict(list)
    for v22 in arms:
        end, d, a = trace(s, half, False, audit=True, v22=v22)
        if not v22:
            validate(ref, end, d)
        if not np.array_equal(a["t_us"], np.arange(0, len(d["v"]), hz//500)*(1_000_000//hz)):
            raise ValueError("clock mismatch "+ref["name"])
        meta = {k:ref[k] for k in ("name", "id", "group", "sport", "dt", "arm", "fixed")}
        meta.update(v22=v22, command_sha256=s["command_sha256"])
        row = dict(meta, **capture(d, end, False, half), **control(d, a, hz), **route(s, d, hz))
        row.update(verdict(row))
        if s["kind"] == "arena":
            row["peak_lane"] = lane(row["peak_y"])
        tables["scores"].append(rounded(row))
        us = a["solve_us"][::5]
        us = us[us > 0]
        if len(us):
            tables["cost"].append(rounded(dict(meta, n=len(us), mean_us=us.mean(),
                p50_us=np.median(us), p99_us=np.percentile(us, 99), max_us=us.max())))
        step = hz//500
        n = len(d["v"])//step
        inner = {k:v[step-1::step] for k, v in d.items()}
        inner.update({k:v[:n] for k,v in a.items()})
        if s["group"] == "response" and end == "time":
            tables["response"].append(rounded(dict(meta, **response(inner))))
        for event in reversals(inner, s["sport"]):
            tables["reversals"].append(rounded(dict(meta, **event)))
        if not v22:
            origin = {k:d[k].copy() for k in COMMON}
            original = row
        else:
            overlap = common(origin, d, hz, s["kind"] == "arena")
            tables["pairs"].append(rounded(dict(meta, **pair(original, row), **overlap)))
        del inner, d, a
    return tables


def summary(rows, pairs):
    chunks = defaultdict(list)
    for row in rows:
        for group in ("all", row["group"]):
            chunks[group, row["sport"], row["dt"], row["v22"]].append(row)
    by_name = {(r["name"],r["v22"]):r for r in pairs}
    for (group, sport, dt, v22), chunk in sorted(chunks.items()):
        out = dict(group=group, sport=sport, dt=dt, v22=v22, n=len(chunk))
        for k in ("live", "line", "strict", "qp_ticks", "solved", "timeout", "infeasible", "invalid",
                  "stale", "missing", "failed_ticks", "fallback_ticks", "limited_ms", "fast_ms", "roll_sat_ms",
                  "pitch_sat_ms", "wheel_sat_ms"):
            out[k] = sum(r[k] for r in chunk)
        for k in ("rim", "tilt", "off_map", "ground"):
            out[k] = sum(r["end"]==k for r in chunk)
        for k in ("peak_mm", "rms_mm", "raw_v_mae", "raw_w_mae", "roll_tau", "pitch_tau"):
            out[k] = np.mean([r[k] for r in chunk])
        if v22:
            ps = [by_name[r["name"],v22] for r in chunk]
            for k in ("live", "line", "strict"):
                out[k+"_won"] = sum(p[k]>0 for p in ps)
                out[k+"_lost"] = sum(p[k]<0 for p in ps)
            for subset, batch in (("common", ps), ("finish", [p for p in ps if p["both_live"]]),
                                  ("pass", [p for p in ps if p["both_strict"]])):
                out[subset+"_n"] = len(batch)
                for k in ("ball_mm", "peak_mm", "raw_v_mae", "raw_w_mae", "travel_m"):
                    if batch:
                        out[subset+"_delta_"+k] = np.mean([p["trial_"+k]-p["base_"+k] for p in batch])
        yield rounded(out)


def run(out, suites, arms, workers, ids=()):
    plans = jobs(suites, ids)
    arms = [0, *dict.fromkeys(v for v in arms if v)]
    out.mkdir(parents=True)
    tables = defaultdict(list)
    for long in (True, False):
        subset = [j for j in plans if (j[0]["duration_us"] > 60_000_000) == long]
        with ThreadPoolExecutor(min(workers, 2) if long else workers) as pool:
            for result in pool.map(lambda j: evaluate(j, arms), subset):
                for name, rows in result.items():
                    tables[name].extend(rows)
    tables["summary"] = list(summary(tables["scores"], tables["pairs"]))
    for name, rows in tables.items():
        suffix = ".tsv" if name in ("response","summary") else ".tsv.gz"
        save(out/(name+suffix), rows)
    print(len(plans), "baseline scores verified,", len(tables["scores"]), "total rows")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--suite", choices=SUITES, nargs="+", default=["quick"])
    p.add_argument("--arms", type=int, nargs="+", default=[0])
    p.add_argument("--workers", type=int, default=12)
    p.add_argument("--ids", nargs="+", help="按清单中的完整场景 ID 覆盖 --suite")
    args = p.parse_args()
    if args.workers < 1 or min(args.arms) < 0:
        p.error("workers must be positive and arms nonnegative")
    run(args.out, args.suite, args.arms, args.workers, args.ids)
