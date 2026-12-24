"""1b 固定球道路配对复测。只用末批做一次标定，监控不参与选优。"""

import argparse
import gzip
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import REF, check, normalize, problems, write
from v761_eval import make_plan, simulate
from v761b_course import BASE


def roads():
    with gzip.open(REF / "rl-v7/transitions/plan.jsonl.gz", "rt") as f:
        plan = [json.loads(line) for line in f][15:]
    assert [s["spec"]["seed"] for s in plan] == list(range(160000000, 160000048))
    return [(c["id"], normalize(c)) for c in plan]


def longest(flags):
    edge = np.diff(np.r_[0, flags.astype(int), 0])
    return max(np.flatnonzero(edge == -1) - np.flatnonzero(edge == 1), default=0)


def measure(job):
    out, arm, w, half, profile, name, s = job
    k = 1 + int(half)
    m, x = simulate(w, dict(s, half=half, profile=profile, audit=True))
    check(len(x) == m["counts"]["physics"], name)
    issues = problems(m)
    check(m["pass"] == (not issues), name)
    for start, end, col, metric, ref in [
        (4500, 5800, 6, "speed_mae", s["speed"]),
        (7000, 8500, 7, "yaw_mae", s.get("yaw", 0)),
        (15000, 16000, 6, "stop_mae", 0),
    ]:
        values = x[start * k - 1 : min(len(x), end * k) - 1, col]
        check(
            m[metric] is None
            if not len(values)
            else abs(abs(values - ref).mean() - m[metric]) < 1e-8,
            name,
        )
    ch = s.get("challenge", {})
    axis = "x" if "push_x_Ns" in ch else "y" if "push_y_Ns" in ch else ""
    wheel = x[:, 31] > 0
    gimbal = x[:, 32] > 0
    err = x[:, 6] - s["speed"]
    req = np.degrees(abs(x[:, 42:44])).max(1)
    accel = x[:, 39:42]
    a = np.linalg.norm(accel, axis=1)
    # Averaged vector over the controller period for the slower motion component.
    n = len(x) // (20 * k)
    block = accel[: n * 20 * k].reshape(n, -1, 3).mean(1)
    r = {
        "arm": arm,
        "half": half,
        "profile": profile,
        "id": name,
        "kind": s["kind"],
        "seed": s["seed"],
        "end": m["end"],
        "seconds": m["duration_s"],
        "passed": m["pass"],
        "issues": "|".join(issues),
        "speed": m["speed_mae"],
        "yaw": m["yaw_mae"],
        "stop": m["stop_mae"],
        "v_ref": s["speed"],
        "lean": m["max_tilt_deg"],
        "max_y": abs(x[:, 11]).max(),
        "wheel_sat": wheel.mean(),
        "gimbal_sat": gimbal.mean(),
        "wheel_sat_ms": longest(wheel) / k,
        "gimbal_sat_ms": longest(gimbal) / k,
        "wheel_nm": abs(x[:, 14:16]).max(),
        "deck_nm": abs(x[:, 16:18]).max(),
        "headroom_nm": x[:, 33:35].min(),
        "joint_deg": np.degrees(abs(x[:, :2])).max(),
        "requested_joint_max_deg": req.max(),
        "above_soft_ms": np.sum(req > 20) / k,
        "above_hard_ms": np.sum(req > 30) / k,
        "center_accel_max": a.max(),
        "center_accel_p99": np.quantile(a, 0.99),
        "jerk20_max": 50 * np.linalg.norm(np.diff(block, axis=0), axis=1).max()
        if n > 1
        else None,
        "roll_rate": abs(x[:, 35]).max(),
        "pitch_rate": abs(x[:, 36]).max(),
        "axis": axis,
        "push": ch.get(f"push_{axis}_Ns", 0.0),
    }
    if axis and len(x) >= 5800 * k:
        e = err[4500 * k - 1 : 5800 * k - 1]
        check(abs(abs(e).mean() - r["speed"]) < 1e-8, name)
        for label, lo, hi in [
            ("before", 0, 500),
            ("impact", 500, 700),
            ("recovery", 700, 1300),
        ]:
            z = e[lo * k : hi * k]
            r[label] = abs(z).mean()
            r[label + "_signed"] = z.mean()
        if axis == "x":
            z = e[500 * k :] * np.sign(r["push"])
            # Use the first return through zero after the impulse-aligned peak.
            peak = np.argmax(z[: 200 * k])
            crossed = np.flatnonzero(z[peak:] <= 0)
            r["first_zero_ms"] = (peak + crossed[0]) / k if len(crossed) else None
            r["opposite_peak"] = max(0.0, -z[peak:].min())
            r["min_mae_at_5200"] = abs(e[: 700 * k]).sum() / (1300 * k)
            r["recovery_budget"] = (0.13 - abs(e[: 700 * k]).sum() / (1000 * k)) / 0.6
            r["pitch_800ms_deg"] = np.degrees(abs(x[5000 * k : 5800 * k, 13]).max())
            r["unload_800ms"] = np.mean(
                x[5000 * k : 5800 * k, 29:31].min(axis=1) <= 0.0
            )
            r["wheel_800ms"] = wheel[5000 * k : 5800 * k].mean()
            r["wheel_peak_800ms"] = abs(x[5000 * k : 5800 * k, 14:16]).max()
            r["wheel_request_peak_800ms"] = abs(x[5000 * k : 5800 * k, 18:20]).max()
    if out and (axis or issues):
        lo = max(0, len(x) - 1500 * k) if m["end"] != "time" else 4500 * k
        np.savez_compressed(
            out / f"{arm}-{int(half)}-{profile}-{s['seed']}.npz",
            trace=x[lo : lo + 1500 * k : 5 * k].astype("f"),
            start_ms=lo / k,
        )
    return r


def flat(job):
    w, (name, s, _) = job
    m, x = simulate(w, s)
    net = 1000 * np.linalg.norm(x[-1, 10:12])
    pitch = np.rad2deg(x[19::20][-1200:, 0].std()) if len(x) >= 20 else None
    passed = m["pass"]
    if name.startswith("park/"):
        passed = m["end"] == "time" and net < 10 and pitch < 0.2
    return {
        "id": name,
        "end": m["end"],
        "passed": passed,
        "pitch": pitch,
        "speed": m["speed_mae"],
        "yaw": m["yaw_mae"],
        "stop": m["stop_mae"],
        "net_mm": 1000 * np.linalg.norm(x[-1, 10:12]),
    }


def monitor(source, out, batch):
    w = np.load(source / f"actor-{batch}.npy")
    plan = [
        c
        for c in make_plan()
        if c[0].startswith("park/") or c[1].get("profile") == "level"
    ]
    check(len(plan) == 87, "flat gate")
    with ThreadPoolExecutor(8) as p:
        rows = list(
            p.map(
                measure,
                [(None, str(batch), w, False, "level", n, s) for n, s in roads()],
            )
        )
        f = list(p.map(flat, [(w, c) for c in plan]))
    write(
        out / f"roads-{batch}.tsv",
        rows,
        list(dict.fromkeys(k for r in rows for k in r)),
    )
    write(out / f"flat-{batch}.tsv", f)
    print(
        batch,
        sum(r["passed"] for r in rows),
        sum(r["end"] == "time" for r in rows),
        sum(r["passed"] for r in rows if r["axis"] == "x"),
        sum(r["passed"] for r in f[:69]),
        sum(r["passed"] for r in f[69:]),
        max(r["net_mm"] for r in f[69:]),
    )


def scenarios():
    plan = roads()
    for name, s in plan:
        yield name, s
        ch = s.get("challenge", {})
        if not any(k.startswith("push_") for k in ch):
            continue
        if "push_x_Ns" in ch:
            for fraction in (0.25, 0.50, 0.75):
                yield (
                    name + f"/scale{int(100 * fraction)}",
                    dict(s, challenge={"push_x_Ns": fraction * ch["push_x_Ns"]}),
                )
        for label, x, y in (
            ("plus", 1, 0),
            ("minus", -1, 0),
            ("left", 0, 1),
            ("right", 0, -1),
            ("none", 0, 0),
        ):
            amp = abs(ch.get("push_x_Ns", ch.get("push_y_Ns")))
            yield (
                name + "/" + label,
                dict(s, challenge={"push_x_Ns": amp * x, "push_y_Ns": amp * y})
                if x
                else dict(s, challenge={"push_y_Ns": amp * y} if y else {}),
            )


def paired(source, out, *, baseline=BASE, labels=("1a", "1b")):
    previous, current = labels
    out.mkdir()
    plan = roads()
    controls = [c for c in scenarios() if c[0].count("/") == 2]
    models = [
        (previous, np.load(baseline)),
        ("ema", np.load(source / "ema.npy")),
        (current, np.load(source / "actor.npy")),
    ]
    jobs = [
        (out, arm, w, h, profile, n, s)
        for arm, w in models
        for h in (False, True)
        for profile in ("level", "follow")
        for n, s in plan
    ]
    jobs.extend(
        (None, arm, w, h, "level", n, s)
        for arm, w in models
        if arm != "ema"
        for h in (False, True)
        for n, s in controls
    )
    # Removing input columns is a frozen-policy sensitivity test, not retraining.
    no_memory = models[-1][1].copy()
    no_memory[: 256 * 134].reshape(256, 134)[:, 128:] = 0
    jobs.extend(
        (None, "no_memory", no_memory, h, "level", n, s)
        for h in (False, True)
        for n, s in plan
    )
    with ThreadPoolExecutor(16) as p:
        rows = list(p.map(measure, jobs))
    check(len(rows) == 880, "road trial count")
    keys = {(r["arm"], r["half"], r["profile"], r["id"]): r for r in rows}
    check(len(keys) == len(rows), "duplicate road")
    for key, r in keys.items():
        if (
            r["axis"]
            and r["id"].count("/") == 1
            and r["arm"] in labels
            and r["profile"] == "level"
        ):
            suffix = (
                ("plus" if r["push"] > 0 else "minus")
                if r["axis"] == "x"
                else ("left" if r["push"] > 0 else "right")
            )
            dup = keys[(*key[:3], r["id"] + "/" + suffix)]
            check(
                all(r[k] == dup[k] for k in ("end", "speed", "yaw", "stop", "lean")),
                "push replay",
            )
    fields = list(dict.fromkeys(k for r in rows for k in r))
    write(out / "roads.tsv", rows, fields)
    summary = []
    for arm in (previous, "ema", current, "no_memory"):
        for h in (False, True):
            for profile in ("level", "follow"):

                def select(a, h=h, profile=profile):
                    return {
                        r["id"]: r
                        for r in rows
                        if r["half"] == h
                        and r["arm"] == a
                        and r["profile"] == profile
                        and r["id"].count("/") == 1
                    }

                q = select(arm)
                if not q:
                    continue
                b = select(previous)
                check(len(q) == len(b) == 48, "missing road")
                shared = [n for n in q if q[n]["passed"] and b[n]["passed"]]
                summary.append(
                    dict(
                        arm=arm,
                        half=h,
                        profile=profile,
                        passed=sum(r["passed"] for r in q.values()),
                        complete=sum(r["end"] == "time" for r in q.values()),
                        rescued="|".join(
                            n for n in q if q[n]["passed"] and not b[n]["passed"]
                        ),
                        lost="|".join(
                            n for n in q if b[n]["passed"] and not q[n]["passed"]
                        ),
                        both=len(shared),
                        **{
                            tag + k: np.mean([t[n][k] for n in shared])
                            for tag, t in (("base_", b), ("", q))
                            for k in ("speed", "yaw", "stop")
                        },
                        push_pass=sum(
                            r["passed"] for r in q.values() if r["axis"] == "x"
                        ),
                    )
                )
    write(out / "summary.tsv", summary)
    print(len(rows), "road reports")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("source", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--batch", type=int)
    a = p.parse_args()
    if a.batch:
        monitor(a.source, a.out, a.batch)
    else:
        paired(a.source, a.out)
