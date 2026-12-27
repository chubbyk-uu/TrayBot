"""同底盘释放小球，先比水平目标和学习托盘，再逐项检查平地门槛。"""
import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import v76_native
from e6 import ROOT, check, problems
from manual import bands, measure
from v7_a import plan as stand
from v761_eval import make_plan
from v761b_eval import roads
from v76pure_eval import save
from v76pure_sample import SPLIT_TRAY, TRAY
from v76tray import frozen_chassis


def cases():
    for name, s, cmd in make_plan():
        if s.get("profile", "level") == "level":
            yield name, s, cmd
    for i, tilt, dx, dy, fx, fy, onset in stand().astype(float):
        yield f"stand/{int(i)}", dict(kind="flat", speed=1.2, test="stand", seed=150000000 + int(i),
                                     ms=10000, tilt=tilt, dx=dx, dy=dy, fx=fx, fy=fy,
                                     onset_ms=round(onset * 1000)), None
    for name, spec in roads():
        yield "road/" + name, spec, None


def simulate(w, tray, half, case, audit=False):
    name, s, cmd = case
    if cmd is None:
        cmd = np.zeros((0, 2))
    else:
        s = dict(kind="flat", speed=1.2, seed=s["seed"], sport=s["sport"], arena=s["arena"])
    report, x = v76_native.free_eval(str(ROOT), json.dumps(dict(s, half=half, audit=audit)), w, cmd, tray)
    m = json.loads(report)
    check(m["valid"] and np.isfinite(x).all(), name)
    k = (1 + half) if audit else 1
    n = m["counts"]["physics"]
    check(len(x) == (n if audit else (n + half) // (1 + half)), name)
    if not len(cmd) and m["end"] == "time" and s.get("test") != "stand":
        for a, b, j, target, key in [(4500, 5800, 6, s["speed"], "speed_mae"),
                                      (7000, 8500, 7, s.get("yaw", 0.), "yaw_mae"),
                                      (15000, 16000, 6, 0., "stop_mae")]:
            if not half or audit:
                check(abs(abs(x[a*k-1:b*k-1, j] - target).mean() - m[key]) < 1e-9, (name, key))
    return m, x


def evaluate(job, *, trace_summary=None):
    path, arm, w, tray, half, case = job
    name, spec, cmd = case
    group = name.split("/")[0]
    physics = cmd is None and group in ("M3", "brake", "slalom", "road")
    m, x = simulate(w, tray, half, case, audit=physics)
    if physics and half:
        x = x[1::2]
    r = dict(arm=arm, half=half, id=name, group=group, seed=spec["seed"], target=spec.get("speed"),
             end=m["end"], seconds=m["duration_s"], speed=m["speed_mae"], yaw=m["yaw_mae"],
             stop=m["stop_mae"], rms=m["ball_rms_mm"], peak=m["ball_peak_mm"],
             tilt=m["max_tilt_deg"], sat=m["saturation_fraction"], net_mm=1000*np.linalg.norm(x[-1, 10:12]),
             passed=m["pass"], issues="", raw_v=None, raw_w=None, pitch=None, roll=None,
             torque3=None, angle1=None, turn_peak=None, time_peak_ms=None)
    if cmd is not None:
        u = measure(spec, arm, half, m, x, cmd)
        if group == "manual":
            r["group"] = spec["id"] if spec["id"].startswith("pad") else (
                "sport" if spec["sport"] else "standard")
        for k in ("speed", "yaw", "raw_v", "raw_w", "stop", "passed", "issues", "torque3", "angle1"):
            r[k] = u[k]
    elif group in ("park", "push", "stand"):
        if m["end"] == "time":
            r["pitch"], r["roll"] = np.rad2deg(x[19::20][-1200:, :2].std(0))
            r["torque3"] = bands(x[:, 14:18])[3]
            r["angle1"] = bands(np.rad2deg(x[:, :2]))[1]
        if group == "park":
            r["passed"] = m["end"] == "time" and r["net_mm"] < 10 and r["pitch"] < .2
        if group == "stand":
            r["passed"] = m["end"] == "time" and r["rms"] < 10
        if not r["passed"]:
            r["issues"] = m["end"] if m["end"] != "time" else group
    else:
        if group == "road":
            issues = problems(m)
        else:
            issues = [] if m["end"] == "time" else [m["end"]]
            for k, limit in (("speed", .10), ("yaw", .10), ("stop", .05), ("rms", 30.), ("peak", 100.)):
                if r[k] is not None and r[k] > limit:
                    issues.append(k)
        check(m["pass"] == (not issues), name)
        r["issues"] = "|".join(issues)
        radius = 1000*np.linalg.norm(x[:, 2:4], axis=1)
        if len(radius) >= 9000:
            r["turn_peak"] = max(radius[5999:8999])
        r["time_peak_ms"] = int(radius.argmax()) + 1
    if path and arm == "ema" and (not r["passed"] or name == "park/830-fixed_mass" or
                                 (group == "M3" and spec["speed"] == 3) or group == "manual"):
        key = f"{int(half)}-{name.replace('/', '_')}"
        np.savez_compressed(path/f"{key}.npz", trace=x[::10, :26].astype("f"),
                            last=x[-500:, :26].astype("f"))
    if trace_summary is not None:
        return r, trace_summary(case, x)
    return r


def summarize(rows, quick):
    def group(name):
        return [r for r in rows if r["group"] == name]

    def passed(name):
        return sum(r["passed"] for r in group(name))

    sizes = dict(M3=30, slalom=26, brake=13)
    if not quick:
        sizes.update(park=18, stand=24, restart=6, standard=20, sport=4, push=2,
                     pad=1, **{"pad-arena": 1, "road": 48})
    for name, count in sizes.items():
        check(len(group(name)) == count, name)
    p = next(r for r in rows if r["id"] == "park/830-fixed_mass")
    fast = [r for r in group("M3") if r["target"] == 3]
    fast_ok = len(fast) == 10 and all(
        r["passed"] and r["speed"] < .1 and r["yaw"] < .1 for r in fast)
    motion = group("M3") + group("brake") + group("slalom")
    complete = sum(r["end"] == "time" for r in motion)
    return dict(arm=p["arm"], half=p["half"], motion=sum(r["passed"] for r in motion),
                complete=complete, **{k: passed(k) for k in sizes},
                road_complete=sum(r["end"] == "time" for r in group("road")),
                fast=fast_ok, drift_mm=p["net_mm"], pitch=p["pitch"], roll=p["roll"],
                proceed=bool(fast_ok and p["passed"] and all(r["passed"] for r in motion)))


def run(source, out, quick=False, workers=16):
    out.mkdir()
    w = frozen_chassis()
    plan = list(cases())
    if quick:
        plan = [c for c in plan if c[0].split("/")[0] in ("M3", "brake", "slalom")
                or c[0] == "park/830-fixed_mass"]
    scores, summary = [], []
    with ThreadPoolExecutor(workers) as pool:
        for arm in (("ema",) if quick else ("level", "ema", "raw")):
            tray = np.zeros(TRAY, "f") if arm == "level" else np.load(source/f"{arm}.npy")
            check(tray.shape in ((TRAY,), (SPLIT_TRAY,)) and tray.dtype == np.float32 and np.isfinite(tray).all(), arm)
            for half in ((False,) if quick else (False, True)):
                jobs = [(None if quick else out, arm, w, tray, half, case) for case in plan]
                rows = list(pool.map(evaluate, jobs))
                scores.extend(rows)
                summary.append(summarize(rows, quick))
                print(summary[-1], flush=True)
    save(out/"scores.tsv", scores)
    save(out/"summary.tsv", summary)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--quick", action="store_true")
    cli.add_argument("--workers", type=int, default=16)
    a = cli.parse_args()
    run(a.source, a.out, a.quick, a.workers)
