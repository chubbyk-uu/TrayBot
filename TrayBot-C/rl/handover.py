"""E2.5-B 诊断。用相同的学生轨迹比较多时刻接管，禁止把干预局计入学生成绩。"""
import argparse
import csv
from pathlib import Path

import numpy as np

from bc_data import masks
from bc_eval import table, weights
from e0 import ROOT, STAND, load_plan, new_run_target
from shadow import collect, digest

ARCHIVE = ROOT/"reference/rl-e25"
MODELS = {"seed1": ROOT/"reference/rl-e2/bc200.npz",
          **{k: ARCHIVE/f"{k}.npz" for k in ("seed2", "seed3", "yaw2", "drift2")}}
GROOVES = ("local/07", "local/08")
TURNS = ("flat/11", "flat/12")
LEAD = (1000, 500, 200, 50)


def reference(name, half):
    model = "full-200-60-124900"+name[-1]+("-yaw" if name == "yaw2" else "")+("-half" if half else "")
    with (ROOT/"reference/rl-e22/scores.tsv").open() as f:
        rows = {r["id"]: r for r in csv.DictReader(f, delimiter="\t") if r["model"] == model}
    if len(rows) != 48:
        raise RuntimeError("开发集记录不完整")
    return rows


def select(name, stand):
    # The archived end times select diagnostic runs only. Controllers never receive them.
    cases = []
    for half in (False, True):
        ref = reference(name, half)
        for c in ([STAND] if stand else load_plan()):
            row = ref.get(c["id"])
            if not stand and c["id"] not in TURNS:
                if name == "yaw2" or (c["id"] not in GROOVES and row["end"] == "time"):
                    continue
            cases.append(dict(id=c["id"], spec=dict(c["spec"], half=half), ref=row))
    return cases


def schedule(ident, row):
    if ident in GROOVES:
        marks = [5000, 5600, 6500, 8000, 10000, 11000]
    elif ident in TURNS:
        marks = [9500, 11200, 12000, 13000]
    elif ident == STAND["id"]:
        marks = [4000, 10000, 14000]
    else:
        marks = []
    end_us = round(row["duration_s"]*1e6)
    times = {ms: 0 for ms in marks if 1000*ms < end_us}
    if row["end"] != "time":
        for lead in LEAD:
            t = (end_us-lead*1000)//10000*10
            if t >= 0:
                times[t] = lead
    return sorted(times.items())


def outcome(row, v, start=0):
    post = slice(start, None)
    ball = 1000*np.linalg.norm(v["ball"][post], axis=1)
    lean = v["motion"][post, 2]
    road = row.get("road", {})
    exit_yaw = v["motion"][v["t"] >= 13000000, 1]
    return dict(end=row["end"], duration_s=row["duration_s"], off_map=road.get("off_map", False),
                covered=road.get("covered", "NA"), full_rms_mm=row["ball_rms_mm"],
                full_peak_mm=row["ball_peak_mm"],
                y_final_m=v["position"][-1, 1], max_abs_y_m=np.abs(v["position"][:, 1]).max(),
                rms_mm=np.sqrt(np.mean(ball**2)), peak_mm=ball.max(), max_tilt_deg=np.rad2deg(lean.max()),
                speed_mae=row["speed_mae"], yaw_mae=row["yaw_mae"],
                exit_yaw_mae=np.abs(exit_yaw).mean() if row["end"] == "time" else "NA",
                stop_mae=row["stop_mae"] if row["end"] == "time" else "NA")


def intervention(f, j, ok):
    def diff(u):
        return (u[1]-u[0])/2
    t, s = f["limited"][j], f["driver_limited"][j]
    return dict(reliable=ok[j], clipped=np.any(t != f["request"][j]),
                recovery=bool(f["recovery"][j].any()), limited_mode=bool(f["limited_mode"][j]),
                yaw_integral=f["yaw_integral"][j], course_error=f["course_error"][j],
                course_blend=f["course_blend"][j], yaw_rate=f["yaw"][j, 0],
                yaw_ref=f["yaw"][j, 1], yaw_demand=f["yaw"][j, 2],
                student_diff=diff(s), teacher_diff=diff(t), student_pitch=s[2], teacher_pitch=t[2],
                student_roll=s[3], teacher_roll=t[3], delta_common=(t[:2]-s[:2]).mean())


def clip_trace(folder, key, ms, hz, v, f, end_ms):
    # Keep a 5 ms time series around the switch and the first termination.
    t = f["t"]/1000
    keep = (abs(t-ms) <= 500) | (t >= end_ms-500)
    idx = np.searchsorted(v["t"], f["t"][keep])
    np.savez_compressed(folder/f"{key}-{ms}-{hz}.npz",
                        **{k: f[k][keep] for k in ("t", "limited", "driver_limited", "applied",
                                                    "yaw_integral", "course_error", "course_blend", "yaw")},
                        **{k: v[k][idx] for k in ("position", "ball", "motion")})


def study(name, stand, jobs, folder, out):
    cases = select(name, stand)
    p = weights(MODELS[name])
    if p["hz"] != 200 or not p["ema"]:
        raise ValueError("需要 200 Hz 学生及完整记忆")
    w = p["weights"]
    base = collect(cases, w, jobs, stand=stand)
    tasks, keys = [], []
    for i, (c, r) in enumerate(zip(cases, base.rows, strict=True)):
        ident, half = c["id"], c["spec"]["half"]
        ref = c["ref"]
        if ref and (ref["end"] != r["end"] or float(ref["duration_s"]) != r["duration_s"] or
                    float(ref["ball_rms_mm"]) != r["ball_rms_mm"] or
                    float(ref["max_abs_y_m"]) != r["road"]["max_abs_y_m"]):
            raise RuntimeError(f"无法复现 {name} {ident} half={half}")
        key = dict(model=name, id=ident, half=half)
        keys.append(key)
        f, v = base.label(i), base.trajectory(i)
        clean, recovery, _ = masks(f)
        ok = clean | recovery
        out["baseline"].append(dict(**key, passed=r["pass"], **outcome(r, v),
                                    path_sha256=digest(base.path[i, :r["counts"]["physics"]])))
        if ident in GROOVES:
            # Test whether the teacher still asks for steering when observed yaw rate settles.
            window = (f["t"] >= 6500000) & (f["t"] < 11000000)
            if window.any():
                delta = (f["limited"][:, 1] - f["limited"][:, 0])/2
                active = window & (f["course_blend"] > .5)
                opposing = active & (delta*f["course_error"] < 0)
                out["steering"].append(dict(**key, samples=window.sum(), active=active.sum(),
                    opposing=opposing.sum(), reliable=(ok & active).sum(),
                    integral_at_limit=(window & (abs(f["yaw_integral"]) >= .35)).sum(),
                    diff_abs_median=np.median(abs(delta[window]))))
        if r["end"] != "time":
            remaining = round(r["duration_s"]*1e6)-f["t"]
            for lo, hi in ((0, 200), (200, 500), (500, 1000)):
                q = (remaining > lo*1000) & (remaining <= hi*1000)
                clipped = np.any(f["limited"] != f["request"], axis=1)
                out["tails"].append(dict(**key, end=r["end"], lo_ms=lo, hi_ms=hi,
                    samples=q.sum(), reliable=ok[q].sum(), clipped=clipped[q].sum(),
                    reliable_clipped=(ok & clipped & q).sum(), recovery=recovery[q].sum()))
        for ms, lead in schedule(ident, r):
            j = ms//5
            out["labels"].append(dict(**key, ms=ms, lead_ms=lead, **intervention(f, j, ok)))
            tasks.extend((i, ms, lead, hz) for hz in (200, 500))
    for offset in range(0, len(tasks), jobs):
        parts = tasks[offset:offset+jobs]
        batch = collect([cases[i] for i, *_ in parts], w, jobs, stand=stand,
                        switches=[(ms, hz) for _, ms, _, hz in parts])
        for k, (i, ms, lead, hz) in enumerate(parts):
            r = batch.rows[k]
            if r["pass"] or r["handover_ms"] != ms or r["teacher_hz"] != hz:
                raise RuntimeError("接管标记错误")
            start = ms*(2 if keys[i]["half"] else 1)
            j = ms//5
            # Match the entire prefix, plus the policy input and independent teacher
            # recommendation on the switching tick (before the commands diverge).
            if digest(base.path[i, :start]) != digest(batch.path[k, :start]):
                raise RuntimeError("接管前物理轨迹不一致")
            np.testing.assert_array_equal(batch.states[k, :j+1], base.states[i, :j+1])
            f, v = batch.label(k), batch.trajectory(k)
            np.testing.assert_array_equal(f["limited"][:j+1], base.label(i)["limited"][:j+1])
            np.testing.assert_array_equal(f["limited"][j], f["driver_limited"][j])
            if hz == 200:
                np.testing.assert_array_equal(f["limited"][j:], f["driver_limited"][j:])
            key = keys[i]
            out["switches"].append(dict(**key, ms=ms, lead_ms=lead, hz=hz, **outcome(r, v, start)))
            if r["end"] != "time" or base.rows[i]["end"] != "time":
                tag = f"{name}-{key['id'].replace('/', '-')}-{int(key['half'])}"
                clip_trace(folder, tag, ms, hz, v, f, r["duration_s"]*1000)
                if hz == 200:
                    clip_trace(folder, tag, ms, 0, base.trajectory(i), base.label(i),
                               base.rows[i]["duration_s"]*1000)
        del batch
    print(name, "stand" if stand else "roads", len(cases), len(tasks), flush=True)


def run(dest, jobs):
    traces = dest/"traces"
    traces.mkdir(parents=True)
    out = {k: [] for k in ("baseline", "tails", "labels", "switches", "steering")}
    for name in MODELS:
        if name != "drift2":
            study(name, False, jobs, traces, out)
        if name != "yaw2":
            study(name, True, jobs, traces, out)
    if len(out["switches"]) != 2*len(out["labels"]):
        raise RuntimeError("接管对照不完整")
    for key, rows in out.items():
        table(dest/f"{key}.tsv", rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--jobs", type=int, default=24)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    run(args.out, args.jobs)
