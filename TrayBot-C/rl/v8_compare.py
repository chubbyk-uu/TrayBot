"""按预算配对已冻结的开发场结果。共同存活窗口取两车较早结束的一拍。"""

import argparse
import json
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from v8_archive import read, save, seal, sha
from v8_baseline import tray_weights
from v76tray_eval import simulate
from v76tray_pairs import window
from v761b_eval import roads


def average(records, key, agg=np.mean):
    items = [float(r[key]) for r in records if r.get(key) not in (None, "")]
    return float(agg(items)) if items else None


def ok(r):
    assert r["passed"] in ("True", "False")
    return r["passed"] == "True"


def finished(r):
    return r["end"] == "time"


def profile(data, half, group):
    rows = data["free"] if group == "hybrid" else data["roads"]
    selected = {
        r["id"].removeprefix("road/"): r
        for r in rows
        if r["half"] == half
        and (r.get("group") == "road" if group == "hybrid" else r["profile"] == group)
    }
    assert len(selected) == 48
    return selected


def common(wheel, table, pool):
    tray = tray_weights()[-1]

    def run(job):
        half, name, spec = job
        m, x = simulate(wheel, tray, half, (name, spec, None), audit=True)
        row = table[(str(half), name)]
        assert row["end"] == m["end"] and float(row["seconds"]) == m["duration_s"]
        assert float(row["rms"]) == m["ball_rms_mm"] and ok(row) == m["pass"]
        return np.column_stack((x[:, 6:8], 1000.0 * np.linalg.norm(x[:, 2:4], axis=1)))

    jobs = [(h, name, spec) for h in (False, True) for name, spec in roads()]
    return {(str(h), name): trace for (h, name, _), trace in zip(jobs, pool.map(run, jobs), strict=True)}


def matches(models, traces, budget, names, half, group, specs):
    maps = {alg: profile(models[name], half, group) for alg, name in names.items()}
    assert maps["ppo"].keys() == maps["sac"].keys() == specs.keys()
    for key, spec in specs.items():
        current = {a: rows[key] for a, rows in maps.items()}
        outcome = {a: int(ok(r)) for a, r in current.items()}
        row = dict(
            budget=budget,
            half=half,
            profile=group,
            id=key,
            kind=spec["kind"],
            seed=spec["seed"],
            shared=all(outcome.values()),
            complete=all(finished(r) for r in current.values()),
            delta_pass=outcome["sac"] - outcome["ppo"],
            delta_time=int(finished(current["sac"])) - int(finished(current["ppo"])),
        )
        for alg, r in current.items():
            assert int(r["seed"]) == spec["seed"]
            for field in ("passed", "end", "seconds", "issues", "rms", "peak", "speed", "yaw", "stop"):
                row[alg + "_" + field] = r.get(field, "")
        if group == "hybrid":
            k = 1 + int(half == "True")
            x = {alg: traces[name][half, key] for alg, name in names.items()}
            n = min(len(v) for v in x.values())
            row["common_s"] = n * 0.001 / k
            for alg, trace in x.items():
                for field, value in window(trace[:n], spec, k).items():
                    row[alg + "_common_" + field] = value
        yield row


def paired_stats(rows):
    for alg in ("ppo", "sac"):
        for name, select in (
            ("all", rows),
            ("complete", [r for r in rows if r["complete"]]),
            ("passed", [r for r in rows if r["shared"]]),
            ("survival", rows),
        ):
            if name == "survival" and rows[0]["profile"] != "hybrid":
                continue
            result = {k: rows[0][k] for k in ("budget", "half", "profile")}
            result.update(
                method=alg,
                cohort=name,
                n=len(select),
                passes=sum(r[alg + "_passed"] == "True" for r in select),
                full=sum(r[alg + "_end"] == "time" for r in select),
                duration=average(select, "common_s" if name == "survival" else alg + "_seconds"),
                gains=sum(r["delta_pass"] == (1 if alg == "sac" else -1) for r in select),
            )
            for field in ("rms", "peak", "speed", "yaw", "stop"):
                key = alg + ("_common_" if name == "survival" else "_") + field
                result[field + "_n"] = sum(r[key] not in (None, "") for r in select)
                result[field] = average(select, key)
            yield result


def slopes(records):
    # A failed or short run remains in the first denominator, never treated as zero drift.
    keys = ("half", "seconds", "kind", "grade")
    for values, count in sorted(Counter(tuple(r[k] for k in keys) for r in records).items()):
        rows = [r for r in records if tuple(r[k] for k in keys) == values]
        assert count == len(rows) == 20
        for deck in ("both", "level", "follow"):
            sub = rows if deck == "both" else [r for r in rows if r["deck"] == deck]
            out = dict(zip(keys, values, strict=True))
            out.update(
                deck=deck,
                total=len(sub),
                ended=sum(finished(r) for r in sub),
                entered=sum(int(r["reach"]) for r in sub),
                stable=sum(float(r["stable_s"]) > 0 for r in sub),
            )
            for prefix in ("before", "entry", "mid"):
                for k in (
                    "mae",
                    "signed",
                    "speed",
                    "cmd",
                    "ref",
                    "pitch_deg",
                    "torque",
                    "sat",
                    "slip",
                    "bias",
                    "visible",
                ):
                    key = prefix + "_" + k
                    out[key] = average(sub, key)
                out[prefix + "_n"] = sum(r[prefix + "_mae"] != "" for r in sub)
            out["stable_s"] = average(sub, "stable_s")
            if out["seconds"] == "40":
                for key in (
                    "release_s",
                    "ref0_s",
                    "still_s",
                    "lock_s",
                    "distance_mm",
                    "locked_mm",
                    "late_on_s",
                    "hidden_sliding_s",
                    "late_visible",
                    "late_bias",
                    "late_park_reward",
                ):
                    out[key + "_n"] = sum(r[key] != "" for r in sub)
                    out[key + "_median"] = average(sub, key, np.median)
                for key in ("zone16", "zone40", "locked_final"):
                    out[key] = sum(r[key] == "1" for r in sub)
                remain = [
                    r
                    for r in sub
                    if r["zone16"] == r["zone40"] == "1" and float(r["late_on_s"]) >= 23.999
                ]
                out["remain"] = len(remain)
                out["remain_mm"] = average(remain, "distance_mm", np.median)
                out["max_mm"] = average(sub, "distance_mm", max)
            yield out


def impulses(rows):
    for half in ("False", "True"):
        for deck in ("level", "follow"):
            records = [
                r for r in rows if r["half"] == half and r["profile"] == deck and r["axis"] == "x"
            ]
            assert len(records) == 4
            for sign in (0, 1, -1):
                selected = [r for r in records if not sign or np.sign(float(r["push"])) == sign]
                row = dict(
                    half=half,
                    deck=deck,
                    sign=sign,
                    total=len(selected),
                    passed=sum(map(ok, selected)),
                    full=sum(map(finished, selected)),
                    measured=sum(bool(r.get("recovery")) for r in selected),
                )
                for key in (
                    "before",
                    "before_signed",
                    "impact",
                    "impact_signed",
                    "recovery",
                    "recovery_signed",
                    "speed",
                    "opposite_peak",
                    "first_zero_ms",
                ):
                    row[key] = average(selected, key)
                yield row


def run(budgets, parent, out):
    all_marks = read(budgets / "budgets.tsv")
    assert len(all_marks) == 4
    out.mkdir()
    models, traces = {}, {}
    slope, impulse, table, summary, matched, cohorts = [], [], [], [], [], []
    specs = dict(roads())
    with ThreadPoolExecutor(16) as pool:
        for mark in all_marks:
            file = budgets / mark["model"]
            name = file.stem
            root = parent / name
            inputs = json.loads((root / "inputs.json").read_text())
            assert sha(file) == inputs["ema"] == mark["sha256"]
            if name not in models:
                data = {k: read(root / f"{k}.tsv.gz") for k in ("roads", "free", "slope", "summary")}
                models[name] = data
                idx = {(r["half"], r["id"][5:]): r for r in data["free"] if r["group"] == "road"}
                traces[name] = common(np.load(file), idx, pool)
                slope.extend(dict(model=name, **r) for r in slopes(data["slope"]))
                impulse.extend(dict(model=name, **r) for r in impulses(data["roads"]))
            table.extend(dict(**mark, **r) for r in models[name]["summary"])
    for budget in ("steps", "clock"):
        names = {m["method"]: Path(m["model"]).stem for m in all_marks if m["budget"] == budget}
        for half in ("False", "True"):
            for group in ("level", "follow", "hybrid"):
                paired = list(matches(models, traces, budget, names, half, group, specs))
                matched.extend(paired)
                cohorts.extend(paired_stats(paired))
                for kind in sorted(set(p["kind"] for p in paired)):
                    summary.extend(
                        dict(kind=kind, **r)
                        for r in paired_stats([p for p in paired if p["kind"] == kind])
                        if r["cohort"] == "all"
                    )
    for key, rows in (
        ("summary", table),
        ("slopes", slope),
        ("impulses", impulse),
        ("matches", matched),
        ("cohorts", cohorts),
        ("terrain", summary),
    ):
        save(out / f"{key}.tsv.gz", rows)
    assert len(matched) == 2 * 2 * 3 * 48
    seal(out)
    print("paired", len(matched), "slopes", len(slope), "cohorts", len(cohorts))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("budgets", "parent", "out"):
        parser.add_argument(arg, type=Path)
    run(**vars(parser.parse_args()))
