"""E4 关闭探索。用同一开发清单、两档积分步长和同一组干净站立观测复测每个检查点。"""

import argparse
import csv
import hashlib
from pathlib import Path

import numpy as np

from bc_eval import table
from e0 import new_run_target, load_plan, STAND
from eval_dagger import timing
from explore_v4 import windows
from v4 import FROZEN, PRIMARY, load, roll
from vibration import high_band, response_tables


def motion_stats(t):
    return dict(mm=1000 * np.mean(t[:, 24] ** 2) ** 0.5, **high_band(t[:, 16:20]))


def inspect(path, name, step, half, base, out, compare=None):
    w = load(path)
    rng = np.random.default_rng(0)
    tag = dict(model=name, step=step, half=half)
    plan = [dict(c, spec=dict(c["spec"], half=half)) for c in load_plan()]
    b = roll([dict(STAND, spec=dict(STAND["spec"], half=half))], w, rng, 0, record=True, stand=True)
    stand = b.rows[0]
    if compare:
        compare(tag, STAND, b, 0)
    cases, phases = [], []
    if stand["end"] == "time":
        phases.append(dict(**tag, id="stand", phase="stand", **motion_stats(b.trace[0, 12000:])))
    else:
        np.savez_compressed(out / f"{name}-{step}-{half}-stand.npz", trace=b.trace[0])
    for start in (0, 24):
        group = plan[start : start + 24]
        b = roll(group, w, rng, 0, record=True)
        for j, (c, r) in enumerate(zip(group, b.rows, strict=True)):
            k = c["id"]
            old = base[str(half), k]
            if name == "dagger":
                for field in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae"):
                    if r[field] != float(old[field]):
                        raise ValueError("冻结权重结果不符")
            if compare:
                compare(tag, c, b, j)
            road = r["road"]
            entry = road["entry_s"]
            n = round(r["duration_s"] * 1000)
            for phase, a, z in windows(c, entry):
                if z <= n:
                    phases.append(dict(**tag, id=k, phase=phase, **motion_stats(b.trace[j, a:z])))
            prev = old["passed"] == "True"
            if not r["pass"]:
                # Retain the state, actions and motor trace at the first violation.
                when = round(r["first_violation_s"] * 1000)
                a, z = max(0, when - 1000), min(n, when + 250)
                np.savez_compressed(
                    out / f"{name}-{step}-{half}-{k.replace('/', '-')}.npz",
                    start_ms=a,
                    trace=b.trace[j, a:z],
                    data=b.data[j, a // 5 : (z + 4) // 5],
                )
            cases.append(
                dict(
                    **tag,
                    id=k,
                    base_pass=prev,
                    passed=r["pass"],
                    end=r["end"],
                    first=r.get("first_violation", "ok"),
                    covered=road["covered"],
                    off_map=road["off_map"],
                    entry_mps=road["entry_mps"],
                    max_y=road["max_abs_y_m"],
                    positive_J=sum(r["cost"]["positive_J"]),
                    negative_J=sum(r["cost"]["negative_J"]),
                    **{
                        j: r[j]
                        for j in (
                            "duration_s",
                            "ball_rms_mm",
                            "ball_peak_mm",
                            "speed_mae",
                            "yaw_mae",
                            "stop_mae",
                            "max_tilt_deg",
                        )
                    },
                )
            )
    ok = [i for i in cases if i["passed"]]
    steady = [i for i in phases if i["phase"] in ("stand", "stop", "idle")]
    info = dict(
        **tag,
        sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        stand=stand["pass"],
        stand_mm=stand["ball_rms_mm"],
        passed=len(ok),
        complete=sum(i["end"] == "time" for i in cases),
        won=sum(not i["base_pass"] for i in ok),
        lost=sum(i["base_pass"] and not i["passed"] for i in cases),
        flat=sum(i["id"].startswith("flat/") for i in ok),
        covered=sum(i["covered"] and not i["off_map"] for i in cases),
        **{k: max((i[k] for i in steady), default="NA") for k in ("roll_hf100", "diff_hf100")},
    )
    for phase in ("stop", "impact", "recovery"):
        u = [i["mm"] for i in phases if i["phase"] == phase]
        info[phase + "_mm"] = np.mean(u) if u else "NA"
    pairs = []
    for label, condition in (("completed", lambda r: r["end"] == "time"), ("passed", lambda r: r["passed"])):
        subset = [
            i
            for i in cases
            if condition(i) and condition(dict(end=base[str(half), i["id"]]["end"], passed=i["base_pass"]))
        ]
        for agent, items in (("before", [base[str(half), i["id"]] for i in subset]), ("after", subset)):
            metrics = {
                k: np.mean([float(i[k]) for i in items]) if items else "NA"
                for k in (
                    "ball_rms_mm",
                    "ball_peak_mm",
                    "speed_mae",
                    "yaw_mae",
                    "stop_mae",
                    "positive_J",
                    "entry_mps",
                )
            }
            pairs.append(dict(**tag, subset=label, agent=agent, n=len(items), **metrics))
    return info, cases, phases, pairs


def write(out, key, rows):
    table(out / (key + ".tsv"), [{k: x if x is not None else "NA" for k, x in i.items()} for i in rows])


def run(folder, out, revised_step=None):
    with (FROZEN / "scores.tsv").open() as f:
        base = {
            (i["half"], i["id"]): i for i in csv.DictReader(f, delimiter="\t") if int(i["seed"]) == PRIMARY
        }
    paths = [("dagger", 0, FROZEN / f"bounded-{PRIMARY}.npz")]
    compare = None
    if revised_step:
        from torque_b import Comparison

        compare = Comparison()
        paths.extend(
            (name, revised_step, folder / name / f"ppo-{revised_step:04}.npz") for name in ("weak", "medium")
        )
    else:
        paths.extend(
            (name, n, folder / name / f"ppo-{n:04}.npz")
            for n in range(20, 101, 20)
            for name in ("free", "anchor")
        )
    out.mkdir(parents=True)
    summaries, roads, phases, pairs = [], [], [], []
    for name, n, path in paths:
        for half in (False, True):
            s, r, p, t = inspect(path, name, n, half, base, out, compare)
            summaries.append(s)
            roads.extend(r)
            phases.extend(p)
            pairs.extend(t)
    for key, rows in [("summary", summaries), ("scores", roads), ("jitter", phases), ("pairs", pairs)]:
        write(out, key, rows)
    if compare:
        write(out, "torque", compare.rows)
    keys = ("model", "step")
    response_tables(paths, out, keys)
    write(out, "timing", timing(paths, keys))
    print(len(roads), "episodes", len(phases), "windows")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--e4b", type=int, choices=[100, 200, 300, 400])
    a = ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.run, a.out, a.e4b)
