"""只读分析 E6 轨迹。主成绩直接取 Evaluation，另对齐六个主体的共同时间。"""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path

import numpy as np
from e6 import MAIN, REF, PUB, FIELDS, check, write, read
from e6_run import standard
from course import METRICS
from vibration import high_band

AXES = ("left", "right", "pitch", "roll")
ROAD = (
    "entry_s",
    "clear_s",
    "covered",
    "off_map",
    "max_abs_y_m",
    "brake_distance_m",
    "brake_time_s",
    "reverse_yaw_mae",
    "push_recovery_s",
    "push_peak_mm",
    "recovery_15_s",
    "local_speed_mae",
    "local_ball_rms_mm",
    "local_ball_peak_mm",
)


def rms(x):
    return np.sqrt(np.mean(np.square(x), axis=0))


def window(r, x, m):
    def mae(lo, hi, col, ref):
        s = x[lo * m : hi * m, col]
        return float(abs(s - ref).mean()) if len(s) else None

    duration = len(x) / (1000 * m)
    road = r.get("road", {})
    entered = road.get("entry_s") is not None and road["entry_s"] <= duration + 1e-9
    u = x[:, 5:9]
    row = dict(
        duration_s=duration,
        ball_rms_mm=rms(x[:, 0]),
        ball_peak_mm=x[:, 0].max(),
        speed_mae=mae(4500, 5800, 1, r["speed"]),
        yaw_mae=mae(7000, 8500, 2, r["yaw"]),
        stop_mae=mae(15000, 16000, 1, 0),
        max_tilt_deg=x[:, 3].max(),
        saturation_fraction=x[:, 4].mean(),
        entry_mps=road["entry_mps"] if entered else None,
        positive_J=x[:, 9].sum(),
        negative_J=x[:, 10].sum(),
        left_m=x[:, 13].min() if road else None,
        right_m=x[:, 14].min() if road else None,
    )
    for i, axis in enumerate(AXES):
        row[axis + "_peak_Nm"] = abs(u[:, i]).max()
        row[axis + "_rms_Nm"] = rms(u[:, i])
    for name, start in [("idle", 1000), ("stop", 15000)]:
        segment = u[start * m : (start + 1000) * m : m]
        hf = high_band(segment) if len(segment) == 1000 else {}
        for axis in ("common", "diff", "pitch", "roll"):
            row[name + "_" + axis] = hf.get(axis + "_hf100")
    return row


def match(r, w):
    for k in (*METRICS, "negative_J"):
        if k not in r:
            continue
        if w[k] is None and r[k] is None:
            continue
        check(
            w[k] is not None and r[k] is not None and abs(w[k] - r[k]) < 1e-8,
            (r["id"], r["arm"], k, w[k], r[k]),
        )
    for axis, peak, avg in zip(AXES, r["peak_Nm"], r["rms_Nm"], strict=True):
        check(abs(w[axis + "_peak_Nm"] - peak) < 1e-8 and abs(w[axis + "_rms_Nm"] - avg) < 1e-8, axis)


def blocks(source):
    arms = json.loads((source / "complete").read_text())
    for folder in sorted(source.glob("[0-9]*")):
        rows = {a: json.loads((folder / (a + ".json")).read_text()) for a in arms}
        data = {a: np.load(folder / (a + ".npy"), mmap_mode="r") for a in arms}
        for i in range(len(rows["mpc21"])):
            group = {a: rows[a][i] for a in arms}
            yield group, {a: data[a][i, : r["counts"]["physics"]] for a, r in group.items()}


def failures(out, r, x, m):
    if not r["pass"]:
        at = round(r.get("first_violation_s", r["duration_s"]) * 1000 * m)
        start = max(0, at - 750 * m)
        np.savez_compressed(
            out / (r["id"].replace("/", "_") + "-" + r["arm"] + ".npz"),
            start=start,
            ms=1 / m,
            frames=x[start : at + 500 * m].astype("f"),
        )


def collect(source, out, plan):
    traces = source / "failures"
    traces.mkdir(exist_ok=True)
    full = []
    prefix = []
    for c, (g, data) in zip(plan, blocks(source), strict=True):
        m = 2 if c["spec"].get("half") else 1
        shortest = min(len(data[a]) for a in MAIN)
        for a, r in g.items():
            check(r["id"] == c["id"] and r["arm"] == a, c)
            x = data[a]
            failures(traces, r, x, m)
            w = window(r, x, m)
            match(r, w)
            road = r.get("road", {})
            row = dict(
                id=r["id"],
                arm=a,
                passed=r["pass"],
                end=r["end"],
                issues=r.get("issues", ""),
                first=r.get("first_violation", ""),
                first_s=r.get("first_violation_s"),
                **w,
                **{k: road.get(k) for k in ROAD},
            )
            # Preserve native floating point results, including the original order of summation.
            row.update({k: r[k] for k in METRICS + ("negative_J",) if k in r})
            if road.get("entry_s") is not None:
                t = round(road["entry_s"] * 1000 * m)
                for lo, hi, k in [(0, 200, "first200"), (200, 1000, "last800")]:
                    if t + hi * m <= len(x):
                        row[k] = abs(x[t + lo * m : t + hi * m, 1] - r["speed"]).mean()
            for k in ("first200", "last800"):
                row.setdefault(k, None)
            mp = r.get("mpc", {})
            for k in ("timeout", "invalid", "waiting", "no_measurement", "no_solution", "stale", "solved"):
                row[k] = mp.get("status", {}).get(k, 0)
            row["fallback"] = mp.get("fallback", 0)
            full.append(row)
            if a in MAIN:
                prefix.append(
                    dict(id=r["id"], arm=a, **(w if shortest == len(x) else window(r, x[:shortest], m)))
                )
    write(out / "scores.tsv", full)
    write(out / "prefix.tsv", prefix)
    return full, prefix


def verify_public(out, full):
    for a in MAIN[:4]:
        name = out / (a + ".tsv")
        write(name, [dict(r, **{"pass": r["passed"]}) for r in full if r["arm"] == a], FIELDS)
        base = (PUB if a != "gate" else REF / "rl-v3d") / name.name
        check(name.read_bytes() == base.read_bytes(), a + " 旧表不匹配")


def group_mean(rows, key):
    vals = [r[key] for r in rows if r[key] is not None]
    return float(np.mean(vals)) if vals else None


def group_stats(rows, ref):
    ends = Counter(r["end"] for r in rows)
    early = [r for r in rows if r["end"] != "time"]
    return dict(
        n=len(rows),
        passed=sum(r["passed"] for r in rows),
        complete=ends["time"],
        early=len(early),
        reasons=",".join(f"{k}={v}" for k, v in sorted(ends.items()) if k != "time"),
        early_mean_s=group_mean(early, "duration_s"),
        survival_s=group_mean(rows, "duration_s"),
        rescued=sum(r["passed"] and not ref[r["id"]]["passed"] for r in rows),
        lost=sum(not r["passed"] and ref[r["id"]]["passed"] for r in rows),
    )


def pair_table(index, tiers):
    pairs = [("mpc21", a) for a in index if a != "mpc21"] + [
        ("classical", "mpc"),
        ("mpc", "mpc21"),
        ("dagger", "ppo"),
        ("gate", "ppo"),
        ("clip200", "bc"),
        ("clip200", "dagger"),
        ("clip200", "ppo"),
        ("bc", "dagger"),
    ]
    rng = np.random.default_rng(612220)
    rows = []
    for tier, ids in tiers.items():
        samples = rng.integers(len(ids), size=(5000, len(ids)))
        for x, y in pairs:
            if x not in index or y not in index:
                continue
            before, after = ([index[a][i] for i in ids] for a in (x, y))
            delta = np.array(
                [int(b["passed"]) - int(a["passed"]) for a, b in zip(before, after, strict=True)]
            )
            lo, hi = np.percentile(delta[samples].sum(axis=1), [2.5, 97.5])
            gain = [i for i, d in zip(ids, delta, strict=True) if d == 1]
            loss = [i for i, d in zip(ids, delta, strict=True) if d == -1]
            row = dict(
                tier=tier,
                base=x,
                model=y,
                n=len(ids),
                rescued=len(gain),
                lost=len(loss),
                net=delta.sum(),
                lo=lo,
                hi=hi,
            )
            for name, field in [("complete", "end"), ("pass", "passed")]:
                both = [
                    i
                    for i in ids
                    if all(index[a][i][field] == ("time" if field == "end" else True) for a in (x, y))
                ]
                row[name] = len(both)
                for k in (*METRICS[1:6], "positive_J", "negative_J"):
                    diff = [index[y][i][k] - index[x][i][k] for i in both]
                    row[name + "_" + k] = float(np.mean(diff)) if diff else None
                    if k == "ball_rms_mm":
                        bounds = (
                            np.percentile(rng.choice(diff, (5000, len(diff))).mean(1), [2.5, 97.5])
                            if diff
                            else (None, None)
                        )
                        row[name + "_lo"], row[name + "_hi"] = bounds
            rows.append(dict(row, gains=",".join(gain), losses=",".join(loss)))
    return rows


def summary(out, plan, full, prefix):
    index = defaultdict(dict)
    pre = defaultdict(dict)
    for r in full:
        index[r["arm"]][r["id"]] = r
    for r in prefix:
        pre[r["arm"]][r["id"]] = r
    tiers = defaultdict(list)
    groups = defaultdict(list)
    for c in plan:
        tier, family, _ = c["id"].split("/")
        tiers[tier].append(c["id"])
        groups[tier, family].append(c["id"])
        if family == "slope":
            groups[tier, c["spec"]["kind"]].append(c["id"])
        if standard(c):
            groups[tier, "standard16"].append(c["id"])
    details = []
    summaries = []
    for (tier, family), ids in list(groups.items()) + [((k, "*"), v) for k, v in tiers.items()]:
        for a, d in index.items():
            details.append(
                dict(tier=tier, family=family, arm=a, **group_stats([d[i] for i in ids], index["mpc21"]))
            )
    for tier, ids in tiers.items():
        complete = [i for i in ids if all(index[a][i]["end"] == "time" for a in MAIN)]
        passed = [i for i in ids if all(index[a][i]["passed"] for a in MAIN)]
        for subset, keys in [("all", ids), ("prefix", ids), ("complete", complete), ("pass", passed)]:
            for a, d in (pre if subset == "prefix" else index).items():
                if subset != "all" and a not in MAIN:
                    continue
                rows = [d[i] for i in keys]
                row = dict(tier=tier, subset=subset, arm=a, n=len(rows))
                for k in list(prefix[0])[2:]:
                    if k in ("speed_mae", "yaw_mae", "stop_mae", "entry_mps", "idle_common", "stop_common"):
                        row[k + "_n"] = sum(r[k] is not None for r in rows)
                    row[k] = group_mean(rows, k)
                row["worst_peak_mm"] = max((r["ball_peak_mm"] for r in rows), default=None)
                summaries.append(row)
    write(out / "groups.tsv", details)
    write(out / "metrics.tsv", summaries)
    write(out / "pairs.tsv", pair_table(index, tiers))
    for t, ids in tiers.items():
        print(
            t,
            len(ids),
            [
                (a, sum(d[i]["passed"] for i in ids), sum(d[i]["end"] != "time" for i in ids))
                for a, d in index.items()
            ],
        )


def compare_half(out, full, plan, base):
    prior = {(r["arm"], r["id"]): r for r in read(base / "scores.tsv")}
    mixed = {c["id"] for c in plan if standard(c)}
    changes = []
    for r in full:
        b = prior[r["arm"], r["id"]]
        changes.append(
            dict(
                arm=r["arm"],
                id=r["id"],
                mixed=r["id"] in mixed,
                original=b["passed"],
                half=r["passed"],
                end1=b["end"],
                end05=r["end"],
                rms1=b["ball_rms_mm"],
                rms05=r["ball_rms_mm"],
                speed1=b["speed_mae"],
                speed05=r["speed_mae"],
            )
        )
    write(out / "sensitivity.tsv", changes)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("suite", choices=["public", "half", "blind", "special"])
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--base", type=Path)
    args = parser.parse_args()
    plan = list(map(json.loads, (args.source / "plan.jsonl").read_text().splitlines()))
    args.out.mkdir()
    full, prefix = collect(args.source, args.out, plan)
    if args.suite == "public":
        verify_public(args.out, full)
    if args.suite == "half":
        compare_half(args.out, full, plan, args.base)
    summary(args.out, plan, full, prefix)
