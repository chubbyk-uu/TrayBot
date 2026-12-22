"""E6 专项工况在看结果前固定。长期驾驶不复用 16 秒任务的判定。"""

import argparse
import json
import os
from pathlib import Path
import numpy as np

from e6 import MAIN, ROOT, REF, MODELS, batch, check, load_plan, read, write
from e6_report import blocks, window, failures, rms, high_band, AXES
from e6_run import simulate


def fixtures():
    plan = []

    def add(group, sub, speed, seed=0, **opts):
        plan.append(
            dict(
                id=f"{group}/{sub}/{len(plan) + 1:03}", spec=dict(kind="flat", speed=speed, seed=seed, **opts)
            )
        )

    for h in json.loads((ROOT / "traybot.json").read_text())["compare_mm"]:
        for mode in ("fixed_mass", "linear_density"):
            params = dict(height=h, mode=mode)
            key = f"{h}-{mode}"
            for speed in (0.3, 1.2, 3.0):
                add("M3", key, speed, test="M3", yaw=0.6, **params)
            for seed in range(20):
                add("M4", key, 1.2, seed, test="M4", yaw=-0.6 if seed % 2 else 0.6, **params)
    for i in range(3, 16):
        speed = i / 5
        add("brake", str(speed), speed, maneuver="brake")
        for yaw in (-0.6, 0.6):
            add("slalom", str(speed), speed, maneuver="slalom", yaw=yaw)
    for c in load_plan():
        if c["id"].startswith("local/") or (
            c["id"].startswith("flat/") and c["spec"].get("maneuver", "straight") in ("straight", "brake")
        ):
            plan.append(dict(c, id="E1/" + c["id"]))
    return plan


def continuous():
    return [
        dict(id="long/" + name + "/01", spec=dict(seed=0, kind=kind, speed=1.2, **options))
        for name, kind, options in [
            ("stand", "flat", dict(test="stand")),
            ("turn", "flat", dict(test="M3", yaw=0.6)),
            ("slalom", "flat", dict(test="M3", yaw=0.6, maneuver="slalom")),
            ("route", "route", dict(mm=10, grade=8, length=6)),
            ("wave", "wave", dict(mm=10, length=1)),
        ]
    ]


def jitter(source, out):
    rows = []
    reference = {(r["id"], r["phase"]): r for r in read(REF / "rl-e1/jitter.tsv")}
    for group, data in blocks(source):
        id = group["mpc21"]["id"]
        if not id.startswith("E1/"):
            continue
        for a, r in group.items():
            starts = (
                dict(idle=1000, cruise=7000, stop=15000)
                if "/flat/" in id
                else dict(impact=round(1000 * r["road"]["entry_s"]))
            )
            for phase, t in starts.items():
                x = data[a][t : t + 1000]
                if len(x) != 1000:
                    continue
                u = x[:, 5:9]
                axes = AXES + ("diff",)
                v = np.column_stack((u, (u[:, 1] - u[:, 0]) / 2))
                power = (
                    abs(np.fft.rfft((v - v.mean(0)) * np.hanning(1000)[:, None], axis=0)) ** 2
                    * 2
                    / (1000 * np.sum(np.hanning(1000) ** 2))
                )
                w = dict(
                    id=id[3:],
                    phase=phase,
                    arm=a,
                    start_ms=t,
                    ball_rms_mm=rms(x[:, 0]),
                    first200=abs(x[:200, 1] - r["speed"]).mean() if phase == "impact" else None,
                    last800=abs(x[200:, 1] - r["speed"]).mean() if phase == "impact" else None,
                    **high_band(u),
                )
                for name, avg, hf in zip(axes, rms(v), np.sqrt(power[30:201].sum(0)), strict=True):
                    w[name + "_rms"] = avg
                    w[name + "_hf"] = hf
                if a == "mpc21":
                    old = reference[id[3:], phase]
                    for k in w.keys() & old.keys() - {"id", "phase"}:
                        check(abs(float(old[k]) - w[k]) < 1e-7, (id, k, old[k], w[k]))
                rows.append(w)
    check(sum(r["arm"] == "mpc21" for r in rows) == len(reference), "E1 窗口遗漏")
    write(out / "jitter.tsv", rows)
    print("E1 windows", len(rows))


def cycles(source, out):
    rows = []
    folder = source / "failures"
    folder.mkdir(exist_ok=True)
    for group, data in blocks(source):
        for a, r in group.items():
            x = data[a]
            if r["end"] != "time":
                failures(folder, dict(r, **{"pass": False, "first_violation_s": r["duration_s"]}), x, 1)
            for i, start in enumerate(range(0, len(x), 16000)):
                segment = x[start : start + 16000]
                reverse = i % 2 == 1
                v = -r["speed"] if reverse and "road" in r else r["speed"]
                yaw = -r["yaw"] if reverse else r["yaw"]
                check(
                    np.allclose(segment[4500:5800, 15], v) and np.allclose(segment[7000:8500, 16], yaw),
                    r["id"],
                )
                w = window(dict(speed=v, yaw=yaw), segment, 1)
                rows.append(
                    dict(
                        id=r["id"],
                        arm=a,
                        end=r["end"],
                        survival=r["duration_s"],
                        cycle=i + 1,
                        x=segment[-1, 11],
                        y=segment[-1, 12],
                        off_map=r.get("road", {}).get("off_map"),
                        **w,
                    )
                )
    write(out / "cycles.tsv", rows)
    print("cycles including partial", len(rows))


def latency(out):
    from eval_dagger import timing

    os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})
    out.mkdir()
    write(out / "inference.tsv", timing([(a, 1249002, REF / MODELS[a]) for a in ["dagger", "ppo"]]))
    plan = [
        dict(id=f"latency/{i}", spec=dict(seed=0, speed=1.2, **s))
        for i, s in enumerate(
            [
                dict(kind="flat", yaw=0.6),
                dict(kind="route", grade=8, mm=10, length=6),
                dict(kind="step", side="left", mm=10),
            ]
        )
    ]
    records = []
    for a in (*MAIN, "clip200"):
        result, _, t = batch(plan, a, jobs=1, bench=True)
        check(all(r["end"] == "time" for r in result), a)
        stride = 5 if a in ("dagger", "ppo") else 2 if a == "classical" else 10
        for phase, k in [("motor", 1), ("decision", stride), ("inner", 2)]:
            if phase == "inner" and stride != 10:
                continue
            v = t[:, 1000::k, :].reshape(-1, 5)
            row = dict(arm=a, phase=phase, cpu=min(os.sched_getaffinity(0)), n=len(v))
            for j, name in enumerate(["update", "control", "step", "solve", "residual_net"]):
                values = v[:, j]
                if j >= 3:
                    values = values[values > 0]
                q = np.percentile(values, [50, 99]) if len(values) else (None, None)
                row[name + "_p50"], row[name + "_p99"] = q
            row.update(over6ms=int((v[:, 3] > 6000).sum()), solves=int((v[:, 3] > 0).sum()))
            records.append(row)
    write(out / "timing.tsv", records)
    print("latency groups", len(records))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("step", choices=["special", "long", "analyze", "latency"])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--source", type=Path)
    arg = parser.parse_args()
    if arg.step == "special":
        simulate(arg.out, fixtures())
    elif arg.step == "long":
        simulate(arg.out, continuous(), repeats=8)
    elif arg.step == "latency":
        latency(arg.out)
    else:
        jitter(arg.source / "special", arg.out)
        cycles(arg.source / "long", arg.out)
