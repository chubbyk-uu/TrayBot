"""从独立输出目录提取停车微调证据。保留基线及每个复测候选的可重建输入。"""

import argparse
import gzip
import json
import shutil
from pathlib import Path

import numpy as np
import torch
from v8_archive import read, save, seal, sha
from v8_compare import ok, profile
from v8_stop import parent
from v8_stop_train import plan, seed

BASE = Path("reference/rl-v82screen/review")


def pair_budget(src, start):
    # Replay the random-number schedule only. Check lane IDs against the actual sample file.
    n = 0
    rng = np.random.default_rng(seed(start) + 34 * 500)
    rows = []
    for j in range(14):
        specs = [
            s
            for bank in range(34 + 4 * j, 38 + 4 * j)
            for s in plan(start, bank)
            if s["task"] in ("slope_stop", "hold", "positive", "negative")
        ]
        when = int(rng.integers(755, 1024))
        rng.standard_normal((len(specs), when, 4), dtype="f")
        rng.standard_normal((len(specs), 128, 4), dtype="f")
        amps = rng.uniform(0.6, 1.5, len(specs))
        for spec, amp in zip(specs, amps, strict=True):
            rows.append({"seed": spec["seed"], "when": when, "stds": amp, "fit": j < 11})
        n += 2 * len(specs) * (when + 128)
    with np.load(src / "q_pairs.npz") as data:
        np.testing.assert_array_equal([r["seed"] for r in rows], data["seeds"])
        assert sum(r["fit"] for r in rows) == int(data["test_at"])
        for r, v, dr in zip(rows, data["valid"], data["dr"], strict=True):
            r.update(valid=v, delta=dr)
    return n, rows


def contrast(src, dst, branch, start):
    stop = json.loads((src / "tune/stop.json").read_text())
    dst.mkdir()
    for name in (
        "pool.tsv",
        "preheat.tsv",
        "probe.tsv",
        "paired.tsv",
        "after.tsv",
        "q-direction.tsv",
    ):
        shutil.copy(src / name, dst)
    for name in ("stop.json", "updates.tsv.gz", "reports.tsv"):
        shutil.copy(src / "tune" / name, dst)
    course = []
    for phase, root in (("warm", src), ("tune", src / "tune")):
        for f in sorted(root.glob("bank-*.json")):
            course.append(
                {
                    "phase": phase,
                    "first": int(f.stem.split("-")[1]),
                    "specs": json.loads(f.read_text()),
                }
            )
    (dst / "course.jsonl.gz").write_bytes(
        gzip.compress(
            "".join(json.dumps(r, separators=(",", ":")) + "\n" for r in course).encode(), mtime=0
        )
    )
    meta = {"start": start, "seed": seed(start), "stop": stop}
    warm = torch.load(src / "ready.pt", weights_only=True, map_location="cpu", mmap=True)
    steps, pairs = pair_budget(src, start)
    save(dst / "q-pairs.tsv.gz", pairs)
    meta.update(
        warm_steps=warm["count"],
        warm_sample_s=warm["sample_s"],
        warm_learn_s=warm["learn_s"],
        paired_sample_steps=steps,
        paired_fit_s=warm["paired_s"],
        tune_steps=stop["step"] * 6144,
    )
    updates = read(dst / "updates.tsv.gz")
    assert len(updates) == stop["step"]
    for key in ("sample_s", "learn_s"):
        meta[key] = sum(float(r[key]) for r in updates)
    meta["screen_s"] = sum(float(r["seconds"]) for r in read(dst / "reports.tsv"))
    (dst / "cost.json").write_text(json.dumps(meta, indent=2) + "\n")
    source = BASE / f"sac-{start}"
    base = {k: read(source / f"{k}.tsv.gz") for k in ("roads", "free")}
    result = []
    delta = []
    for check in sorted((src / "tune").glob("[0-9]*")):
        point = dst / check.name
        point.mkdir()
        weights = np.load(check / "ema.npy")
        old = parent(start)
        np.testing.assert_array_equal(weights[: len(old)], old)
        shutil.copy(check / "ema.npy", point)
        shutil.copy(check / "effect.tsv", point)
        assert len(read(point / "effect.tsv")) == 20
        for f in check.glob("*.tsv.gz"):
            shutil.copy(f, point)
        if not (check / "dev/SHA256SUMS").exists():
            continue
        assert (check / "trace/hill-traces.tsv.gz").exists()
        for name in ("dev", "margin"):
            shutil.copytree(check / name, point / name)
        assert json.loads((point / "dev/inputs.json").read_text())["ema"] == sha(point / "ema.npy")
        for line in (point / "dev/SHA256SUMS").read_text().splitlines():
            digest, rel = line.split()
            assert sha(point / "dev" / rel) == digest
        scores = read(point / "dev/summary.tsv.gz")
        safety = read(point / "margin/summary.tsv")
        current = {k: read(point / "dev" / f"{k}.tsv.gz") for k in ("roads", "free")}
        for score, safe in zip(scores, safety, strict=True):
            half = score["half"]
            assert half == safe["half"]
            fields = (
                "level",
                "pulse",
                "follow",
                "reverse",
                "standard",
                "park",
                "max_mm",
                "speed",
                "yaw",
                "level_road",
                "level_complete",
                "follow_road",
                "follow_complete",
                "hybrid_motion",
                "hybrid_park",
                "hybrid_standard",
                "hybrid_road",
                "hybrid_road_complete",
                "hybrid_stand",
                "hybrid_drift_mm",
                "fixed30_rms",
            )
            result.append(
                dict(branch=branch, batch=int(point.name), **{k: score[k] for k in fields}, **safe)
            )
            for group in ("level", "follow", "hybrid"):
                a, b = profile(base, half, group), profile(current, half, group)
                assert a.keys() == b.keys()
                for key in a:
                    u, v = a[key], b[key]
                    delta.append(
                        {
                            "branch": branch,
                            "batch": int(point.name),
                            "half": half,
                            "group": group,
                            "id": key,
                            "passed": ok(v),
                            "change": int(ok(v)) - int(ok(u)),
                            "before": u["end"],
                            "after": v["end"],
                            "before_issues": u["issues"],
                            "after_issues": v["issues"],
                            "old_speed": u["speed"],
                            "speed": v["speed"],
                            "old_yaw": u["yaw"],
                            "yaw": v["yaw"],
                            "old_ball": u.get("rms"),
                            "ball": v.get("rms"),
                        }
                    )
        if (check / "trace/hill-traces.tsv.gz").exists():
            alarms = set()
            for h in (0, 1):
                for r in read(point / f"margin/stops-{h}.tsv.gz"):
                    if r["grade"] == "12" and r["kind"] == "uphill" and r["alarm25"] == "True":
                        alarms.add((r["half"], r["height"], r["mode"], r["deck"]))
            if alarms:
                ids = read(check / "trace/hill-stop.tsv.gz")
                bad = {
                    r["case"]
                    for r in ids
                    if (r["half"], r["height"], r["mode"], r["deck"]) in alarms
                }
                assert len(bad) == len(alarms)
                save(point / "hill-stop.tsv.gz", ids)
                save(
                    point / "alarms.tsv.gz",
                    [r for r in read(check / "trace/hill-traces.tsv.gz") if r["case"] in bad],
                )
    return result, delta


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    args.out.mkdir()
    results = []
    deltas = []
    for arm, n in (("primary", 8050), ("backup", 6700)):
        r, d = contrast(args.root / arm, args.out / arm, arm, n)
        results += r
        deltas += d
    assert len(results) == 8 and len(deltas) == 1152
    save(args.out / "summary.tsv", results)
    save(args.out / "pairs.tsv.gz", deltas)
    shutil.copy(args.root / "road-origin.tsv", args.out)
    baselines = read(args.root / "parents.tsv")
    assert len(baselines) == 400
    previous = read(BASE / "stops.tsv.gz")

    def ident(r):
        return tuple(r[k] for k in ("batch", "half", "deck", "mode", "height"))

    known = {ident(r): r for r in previous if r["kind"] == "uphill" and r["grade"] == "12"}
    for r in baselines:
        if r["grade"] == "12":
            old = known[ident(r)]
            assert all(r[k] == old[k] for k in ("end", "locked_final", "alarm25"))
            assert abs(float(r["distance_mm"]) - float(old["distance_mm"])) < 1e-5
    save(args.out / "parents.tsv.gz", baselines)
    seal(args.out)
