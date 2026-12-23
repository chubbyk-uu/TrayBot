"""从同一场次的逐场记录生成分层与成对比较。"""

from pathlib import Path
import sys
from collections import Counter, defaultdict
import shutil
from e6 import read, write, check, PUB
from v41_dual_report import compress, mean, verify_public
from v6_eval import models


def road(z, out, suite):
    d = z / suite
    full, shared = [read(d / f"{k}.tsv") for k in ("full", "shared")]
    arms = [a for a, _, _ in models(z / "freeze")]
    lookup = {(r["id"], r["arm"]): r for r in full}
    groups = defaultdict(list)
    if suite == "public":
        verify_public(full)
        prior = {r["id"]: r["pass"] for r in read(PUB / "mpc21.tsv")}
        check(all(prior[r["id"]] == r["passed"] for r in full if r["arm"] == "mpc21"), "公开判定不同")
    if suite == "half":
        before = {(r["id"], r["arm"]): r for r in read(z / "public/full.tsv")}
    check(len(lookup) == len(full) == len(arms) * len((d / "plan.jsonl").read_text().splitlines()), suite)
    changes = []
    for r, w in zip(full, shared, strict=True):
        id, arm = r["id"], r["arm"]
        check((id, arm) == (w["id"], w["arm"]) and arm in arms, "共同窗口")
        tier, family, *_ = id.split("/")
        for k in ["all", family]:
            groups[tier, k, arm].append((r, w))
        other = before[id, arm] if suite == "half" else lookup[id, "mpc21"]
        if (r["passed"], r["end"]) != (other["passed"], other["end"]):
            changes.append(
                dict(
                    id=id,
                    arm=arm,
                    before=other["passed"],
                    after=r["passed"],
                    prior_end=other["end"],
                    end=r["end"],
                    issues=r["issues"],
                )
            )
    metrics, counts = [], []
    for (tier, family, arm), pairs in groups.items():
        rows = [r for r, _ in pairs]
        failed = [r for r in rows if r["end"] != "time"]
        reasons = Counter(r["end"] for r in failed)
        missed = [r for r in rows if r["end"] == "time" and r["passed"] == "False"]
        counts.append(
            dict(
                tier=tier,
                family=family,
                arm=arm,
                n=len(rows),
                passed=sum(r["passed"] == "True" for r in rows),
                early=len(failed),
                reasons=",".join(f"{k}={v}" for k, v in sorted(reasons.items())),
                mean_early_s=mean(failed, "duration_s"),
                missed=len(missed),
                speed_misses=sum(bool(r["speed_mae"]) and float(r["speed_mae"]) > 0.1 for r in missed),
                rescued=sum(r["vs_mpc"] == "1" for r in rows),
                lost=sum(r["vs_mpc"] == "-1" for r in rows),
            )
        )
        if family != "all":
            continue
        for scope, g in [
            ("full", rows),
            ("shared", [w for _, w in pairs]),
            ("finished", [r for r in rows if r["complete"] == "True"]),
            ("passed", [r for r in rows if r["unanimous"] == "True"]),
            ("vs_mpc_finished", [r for r in rows if r["end"] == lookup[r["id"], "mpc21"]["end"] == "time"]),
            (
                "vs_mpc_passed",
                [r for r in rows if r["passed"] == lookup[r["id"], "mpc21"]["passed"] == "True"],
            ),
        ]:
            for source in [arm, "baseline"] if scope.startswith("vs_") else [arm]:
                values = g if source == arm else [lookup[r["id"], "mpc21"] for r in g]
                keys = list(rows[0])
                metrics.append(
                    dict(
                        tier=tier,
                        arm=arm,
                        scope=scope,
                        source=source,
                        n=len(values),
                        **{k: mean(values, k) for k in keys[keys.index("duration_s") :]},
                        **{
                            k + "_n": sum(bool(r[k]) for r in values)
                            for k in ("stop_mae", "speed_mae", "yaw_mae", "entry_mps")
                        },
                    )
                )
    write(out / f"{suite}-groups.tsv", counts)
    write(out / f"{suite}-metrics.tsv", metrics)
    if changes:
        write(out / f"{suite}-changes.tsv", changes)
    for k in ["full", "shared", "impact"]:
        compress(d / f"{k}.tsv", out / f"{suite}-{k}.tsv.gz")
    if suite in ("half", "special"):
        shutil.copyfile(d / "plan.jsonl", out / f"{suite}.jsonl")
    print(suite, len(full), len(changes))


def manual(z, out):
    d = z / "manual"
    rows = read(d / "drive.tsv")
    windows = read(d / "windows.tsv")
    groups = defaultdict(list)
    for r in rows:
        group = "pad" if r["case"] == "pad" else "restart" if r["case"].startswith("restart") else "manual"
        groups[group, r["sport"], r["half"], r["arm"]].append(r)
    summary = []
    for (group, sport, half, arm), cases in groups.items():
        summary.append(
            dict(
                group=group,
                sport=sport,
                half=half,
                arm=arm,
                n=len(cases),
                passed=sum(r["passed"] == "True" for r in cases),
                finished=sum(r["end"] == "time" for r in cases),
                **{
                    k: mean(cases, k) for k in ("ball", "peak", "speed", "yaw", "stop", "angle3", "torque3")
                },
            )
        )
    check(len(rows) == 2 * 37 * len(list(models(z / "freeze"))) and windows, "驾驶清单")
    write(out / "manual.tsv", summary)
    for f in d.glob("*.tsv"):
        shutil.copyfile(f, out / f.name)
    print("manual", len(rows), len(windows))


if __name__ == "__main__":
    z, out = map(Path, sys.argv[1:3])
    out.mkdir(exist_ok=True)
    for suite in sys.argv[3:]:
        if suite == "manual":
            manual(z, out)
        elif suite == "timing":
            shutil.copyfile(z / "timing.tsv", out / "timing.tsv")
        else:
            road(z, out, suite)
