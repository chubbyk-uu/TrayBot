"""E2.5-D 在同一学生轨迹上分通道接管，区分停车、出弯和过槽的误差。"""
import argparse
import csv
from pathlib import Path

import numpy as np

from bc_data import masks
from bc_eval import table, weights
from dagger import SEEDS, baseline
from e0 import ROOT, STAND, load_plan, new_run_target
from handover import GROOVES, TURNS
from shadow import collect, digest

ARCHIVE = ROOT/"reference/rl-e25c"
PARTS = {"common": 1, "diff": 2, "pitch": 4, "roll": 8, "all": 15}


def modes(u):
    l, r, pitch, roll = u.T
    return np.column_stack(((l+r)*.5, (r-l)*.5, pitch, roll))


def peak(u):
    # Full motor band including slow sway. E1's 30–200 Hz band excludes this.
    x = (u-u.mean())*np.hanning(len(u))
    return (abs(np.fft.rfft(x))[1:].argmax()+1)*1000/len(u) if np.any(x) else 0.


def rms(x):
    return np.sqrt(np.mean(x**2))


def summary(v, phase, lo, hi, step):
    # Motor boundary every 1 ms, shadow and student requests every 5 ms.
    sl = slice(lo*step, hi*step, step)
    take = slice(lo//5, hi//5)
    if len(v["t"][sl]) != hi-lo:
        raise ValueError("缺少完整诊断窗")
    u = modes(v["applied"][sl])
    x, y = v["ball"][sl].T*1000
    yaw = v["motion"][sl, 1]
    stats = dict(phase=phase, start_ms=lo, end_ms=hi, x_rms=rms(x), y_rms=rms(y),
                 ball_mm=np.hypot(rms(x), rms(y)), yaw_mae=abs(yaw).mean(),
                 yaw_mean=yaw.mean(), yaw_hz=peak(yaw), speed_abs=abs(v["motion"][sl, 0]).mean())
    for i, name in enumerate(("common", "diff", "pitch", "roll")):
        stats[name+"_ac"] = u[:, i].std()
        stats[name+"_hz"] = peak(u[:, i])
    return stats


def comparison(f, lo, hi):
    ok, rec, _ = masks(f)
    take = slice(lo//5, hi//5)
    a = modes(f["driver_limited"][take])
    b = modes(f["limited"][take])
    prev = modes(f["previous"][take])
    obs = f["yaw"][take, 0]
    stats = dict(labels=len(a), reliable=(ok | rec)[take].sum(),
                 recovery=rec[take].sum(), student_diff_yaw=(a[:, 1]*obs).mean(),
                 teacher_diff_yaw=(b[:, 1]*obs).mean(), yaw_p95=np.percentile(abs(obs), 95),
                 prev_diff_p95=np.percentile(abs(prev[:, 1]), 95),
                 prev_pitch_p95=np.percentile(abs(prev[:, 2]), 95))
    for i, name in enumerate(("common", "diff", "pitch", "roll")):
        x, y = a[:, i], b[:, i]
        stats[name+"_student"] = x.std()
        stats[name+"_teacher"] = y.std()
        stats[name+"_corr"] = np.corrcoef(x, y)[0, 1] if x.std() and y.std() else "NA"
    return stats


def course(v, f, step):
    # Yaw from the free body's post-integration quaternion, for analysis only.
    result = {}
    for ms in (5000, 5600, 6500, 8000, 9000):
        i = ms*step
        names = ("heading_deg", "y_m", "yaw", "course_rad", "blend", "driver_diff", "teacher_diff")
        data = ("NA",)*len(names)
        if i < len(v["t"]):
            w, a, b, c = v["qpos"][i-1, 3:7]
            angle = np.rad2deg(np.arctan2(2*(w*c+a*b), 1-2*(b*b+c*c)))
            j = ms//5
            diff = [(f[k][j, 1]-f[k][j, 0])*.5 for k in ("driver_limited", "limited")]
            data = (angle, v["position"][i, 1], v["motion"][i, 1], f["course_error"][j],
                    f["course_blend"][j], *diff)
        result.update({k+str(ms): z for k, z in zip(names, data, strict=True)})
    return result


def intervals(ident):
    if ident == STAND["id"]:
        return [("stand", 12000, 16000)]
    if ident in TURNS:
        return [("exit", 13000, 16000)]
    if ident in GROOVES:
        return []
    return [("idle", 1000, 2000), ("cruise", 7000, 8000), ("stop", 15000, 16000)]


def schedule(ident):
    if ident in GROOVES:
        return [(ms, part) for ms in (5600, 6500) for part in ("diff", "all")]
    return [(10000 if ident == STAND["id"] else 13000, part) for part in PARTS]


def study(cases, w, jobs, ref, out, tables, tag, stand):
    base = collect(cases, w, jobs, stand=stand)
    tasks = []

    def record(batch, i, case, ms=0, part="student"):
        ident, half = case["id"], case["spec"]["half"]
        step = 2 if half else 1
        r, f, v = batch.rows[i], batch.label(i), batch.trajectory(i)
        key = dict(**tag, id=ident, half=half, switch_ms=ms, part=part)
        tables["runs"].append(dict(**key, end=r["end"], duration_s=r["duration_s"],
            max_abs_y_m=abs(v["position"][:, 1]).max(), off_map=r.get("road", {}).get("off_map", False),
            ball_mm=r["ball_rms_mm"], yaw_mae=r["yaw_mae"] if r["yaw_mae"] is not None else "NA",
            stop_mae=r["stop_mae"] if r["stop_mae"] is not None else "NA",
            clipped=np.any(f["driver_limited"] != v["request"][::step*5], axis=1)[ms//5:].sum(),
            sha256=digest(batch.path[i, :len(v["t"])])))
        if ident in GROOVES:
            tables["grooves"].append(dict(**key, **course(v, f, step)))
        for phase, lo, hi in intervals(ident):
            if lo < ms or len(v["t"]) < hi*step:
                continue
            tables["windows"].append(dict(**key, **summary(v, phase, lo, hi, step)))
            if not ms:
                tables["labels"].append(dict(**key, phase=phase, **comparison(f, lo, hi)))
        if not ms and (stand or r["end"] != "time" or ident in GROOVES):
            keep = (f["t"] >= (len(f["t"])-400)*5000) | (abs(f["t"]-5600000) <= 1000000)
            if stand:
                keep[:] = True
            name = f'{tag["mode"]}-{tag["seed"]}-{ident.replace("/", "-")}-{step}'
            np.savez_compressed(out/"traces"/name, **{k: f[k][keep] for k in
                ("t", "limited", "driver_limited", "applied", "yaw", "yaw_integral", "course_error",
                 "course_blend")},
                **{k: v[k][::5*step][keep] for k in ("ball", "position", "motion")})

    for i, case in enumerate(cases):
        ident, half = case["id"], case["spec"]["half"]
        row = base.rows[i]
        prev = ref[tag["mode"], tag["seed"], half, ident]
        if (row["end"], row["ball_rms_mm"], row["yaw_mae"]) != prev:
            raise RuntimeError(f"复测不一致 {tag} {ident} {half}")
        record(base, i, case)
        if tag["mode"] != "bc":
            tasks.extend((i, ms, part) for ms, part in schedule(ident) if ms < row["ticks"])
    for offset in range(0, len(tasks), jobs):
        group = tasks[offset:offset+jobs]
        batch = collect([cases[i] for i, _, _ in group], w, jobs, stand=stand,
                        switches=[(ms, 200) for _, ms, _ in group],
                        teacher_masks=[PARTS[part] for _, _, part in group])
        for j, (i, ms, part) in enumerate(group):
            n = ms*(2 if cases[i]["spec"]["half"] else 1)
            if batch.rows[j]["pass"] or batch.rows[j]["teacher_mask"] != PARTS[part]:
                raise RuntimeError("接管标记错误")
            if not np.array_equal(base.path[i, :n], batch.path[j, :n]):
                raise RuntimeError("接管之前的轨迹改变")
            record(batch, j, cases[i], ms, part)


def main(out, jobs):
    ref = {}
    for file in ("scores", "summary"):
        with (ARCHIVE/f"{file}.tsv").open() as stream:
            for r in csv.DictReader(stream, delimiter="\t"):
                key = (r["mode"], int(r["seed"]), r["half"] == "True", r.get("id", STAND["id"]))
                if file == "scores":
                    yaw = float(r["yaw_mae"]) if r["yaw_mae"] else None
                    ref[key] = (r["end"], float(r["ball_rms_mm"]), yaw)
                else:
                    ref[key] = ("time", float(r["stand_rms_mm"]), float(r["stand_yaw"]))
    tables = {name: [] for name in ("runs", "windows", "labels", "grooves")}
    (out/"traces").mkdir(parents=True)
    plan = [c for c in load_plan() if c["id"] in GROOVES+TURNS or c["id"].startswith("flat/")
            and c["spec"].get("maneuver", "straight") in ("straight", "brake")]
    for seed in SEEDS:
        for mode in ("bc", "equal", "taper"):
            w = weights(baseline(seed) if mode == "bc" else ARCHIVE/f"{mode}-{seed}.npz")["weights"]
            for stand in (True, False):
                cases = [dict(c, spec=dict(c["spec"], half=h)) for h in (False, True)
                         for c in ([STAND] if stand else plan)]
                study(cases, w, jobs, ref, out, tables, dict(mode=mode, seed=seed), stand)
    for name, rows in tables.items():
        table(out/f"{name}.tsv", rows)
    print({name: len(rows) for name, rows in tables.items()})


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--jobs", type=int, default=24)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    main(args.out, args.jobs)
