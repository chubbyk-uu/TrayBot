"""只读汇总。分层报告，按同一组场次比较。"""

import gzip
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path

from e6 import PUB, check, read, write
from v41_unseen import seal

METRICS = [
    "duration_s",
    "ball_rms_mm",
    "ball_peak_mm",
    "speed_mae",
    "yaw_mae",
    "stop_mae",
    "entry_mps",
    "max_tilt_deg",
    "saturation_fraction",
    "positive_J",
    "negative_J",
    "idle_pitch",
    "idle_roll",
    "stop_pitch",
    "stop_roll",
]


def compress(path, out):
    data = path.read_bytes()
    with out.open("xb") as f:
        f.write(gzip.compress(data, compresslevel=6, mtime=0))
    check(gzip.decompress(out.read_bytes()) == data, path)


def mean(rows, key):
    values = [float(v[key]) for v in rows if v[key] != ""]
    return statistics.mean(values) if values else ""


def verify_public(rows):
    original = {r["id"]: r for r in read(PUB / "mpc21.tsv")}
    for r in rows:
        if r["arm"] != "mpc21":
            continue
        prior = original.pop(r["id"])
        for k in prior.keys() & r.keys():
            if r[k] != prior[k]:
                check(k in METRICS and abs(float(r[k]) - float(prior[k])) < 1e-8, (k, r[k], prior[k]))
    check(not original, "公开集缺失")


def compare(rows, arms, out, suite):
    lookup = {(r["id"], r["half"], r["arm"]): r for r in rows}
    differences = []
    for r in rows:
        arm = r["arm"]
        tests = []
        if arm != "mpc21":
            tests.append("mpc21")
        if arm.endswith("-quiet"):
            tests.append(arm.split("-")[0])
        if arm.startswith("P"):
            tests.append("D" + arm[1:])
        if suite == "half":
            tests.append("1ms")
        for name in tests:
            before = arms[r["id"], arm] if name == "1ms" else lookup[r["id"], r["half"], name]
            if (before["pass"], before["end"]) == (r["pass"], r["end"]):
                continue
            differences.append(
                {
                    "id": r["id"],
                    "half": r["half"],
                    "base": name,
                    "arm": arm,
                    "old_pass": before["pass"],
                    "new_pass": r["pass"],
                    "old_end": before["end"],
                    "new_end": r["end"],
                    "old_s": before["duration_s"],
                    "new_s": r["duration_s"],
                }
            )
    if differences:
        write(out / f"{suite}-changes.tsv", differences)


def spread(rows, out, suite):
    groups = defaultdict(list)
    for r in rows:
        if r["family"] == "all" and r["arm"] != "mpc21":
            tag = r["arm"][0] + r["arm"][2:]
            groups[r["half"], r["tier"], tag].append(r)
    table = []
    for (half, tier, tag), g in groups.items():
        check(len(g) == 3, tag)
        g.sort(key=lambda r: r["arm"])
        passed = [r["passed"] for r in g]
        table.append(
            {
                "half": half,
                "tier": tier,
                "policy": tag,
                "n": g[0]["n"],
                "seed1": passed[0],
                "seed2": passed[1],
                "seed3": passed[2],
                "median": statistics.median(passed),
                "worst": min(passed),
                "max_early": max(r["early"] for r in g),
            }
        )
    write(out / f"{suite}-seeds.tsv", table)


def roads(z, out, suite, arms):
    root = z / suite
    data = read(root / "full.tsv")
    shared = read(root / "shared.tsv")
    if suite == "public":
        verify_public(data)
    by_id = defaultdict(dict)
    groups = defaultdict(list)
    for r, w in zip(data, shared, strict=True):
        id, arm, half = r["id"], r["arm"], r["half"]
        check((id, arm, half) == (w["id"], w["arm"], w["half"]), "共同窗口错位")
        by_id[id, half][arm] = r
        parts = id.split("/")
        tier = parts[0] if suite != "dev" else "dev"
        family = parts[1] if suite != "dev" else parts[0]
        for f in ["all", family]:
            groups[half, tier, f, arm].append((r, w))
    check(len(data) == len(by_id) * len(arms) and all(set(g) == set(arms) for g in by_id.values()), suite)
    prior = {}
    if suite == "half":
        prior = {(r["id"], r["arm"]): r for r in read(z / "public/full.tsv")}
    compare(data, prior, out, suite)
    for name in ["full", "shared"]:
        compress(root / (name + ".tsv"), out / f"{suite}-{name}.tsv.gz")
    counts = []
    metrics = []
    for (half, tier, family, a), pairs in groups.items():
        rows = [r for r, _ in pairs]
        early = [r for r in rows if r["end"] != "time"]
        ends = Counter(r["end"] for r in early)
        base = {"half": half, "tier": tier, "family": family, "arm": a}
        counts.append(
            dict(
                base,
                n=len(rows),
                passed=sum(r["pass"] == "True" for r in rows),
                early=len(early),
                reasons=",".join(f"{k}={v}" for k, v in sorted(ends.items())),
                early_mean_s=mean(early, "duration_s"),
                rescued=sum(r["vs_mpc"] == "1" for r in rows),
                lost=sum(r["vs_mpc"] == "-1" for r in rows),
                quiet_wins=sum(r["vs_raw"] == "1" for r in rows),
                quiet_losses=sum(r["vs_raw"] == "-1" for r in rows),
            )
        )
        if family != "all":
            continue
        for name, group in [
            ("all", rows),
            ("prefix", [w for _, w in pairs]),
            ("complete", [r for r in rows if r["complete"] == "True"]),
            ("pass", [r for r in rows if r["unanimous"] == "True"]),
        ]:
            metrics.append(
                dict(
                    base,
                    scope=name,
                    **{k: mean(group, k) for k in METRICS},
                    speed_n=sum(bool(r["speed_mae"]) for r in group),
                    yaw_n=sum(bool(r["yaw_mae"]) for r in group),
                    stop_n=sum(bool(r["stop_mae"]) for r in group),
                    n=len(group),
                )
            )
    spread(counts, out, suite)
    write(out / f"{suite}-groups.tsv", counts)
    write(out / f"{suite}-metrics.tsv", metrics)
    print(suite, len(data), "rows")


def drive(z, out, suite):
    by = defaultdict(list)
    for r in read(z / suite / "drive.tsv"):
        profile = "pad" if r["case"] == "pad" else "sport" if r["sport"] == "True" else "standard"
        by[r["half"], profile, r["arm"]].append(r)
    rows = []
    for (half, profile, a), group in by.items():
        rows.append(
            {
                "half": half,
                "profile": profile,
                "arm": a,
                "n": len(group),
                "passed": sum(r["passed"] == "True" for r in group),
                "early": sum(r["end"] != "time" for r in group),
                "peak": max(float(r["peak"]) for r in group),
                **{k: mean(group, k) for k in ("speed", "yaw", "ball", "stop")},
                "stop_violations": sum(float(r["stop"] or 0) > 0.05 for r in group),
            }
        )
    write(out / f"{suite}-groups.tsv", rows)
    for name in ("drive", "windows"):
        compress(z / suite / (name + ".tsv"), out / f"{suite}-{name}.tsv.gz")
    print(suite, len(rows), "groups")


if __name__ == "__main__":
    z, out = map(Path, sys.argv[1:3])
    out.mkdir()
    arms = seal(z)["arms"]
    for suite in sys.argv[3:] or ["dev", "public", "special", "half", "manual", "restart", "blind"]:
        if suite in ("manual", "restart"):
            drive(z, out, suite)
        else:
            roads(z, out, suite, arms)
