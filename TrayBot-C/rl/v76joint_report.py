"""汇总联合训练的实际到达率、独立检查点与末批复测。"""
import gzip
import hashlib
import json
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np
from v76joint_course import BANKS, QUOTA, RAMP, limits, plan
from v76joint_eval import CHECKS, LAST, diagnostics
from v76pure_audit import table
from v76pure_eval import save
from v76pure_report import archive_screen, fast_windows, paired, read, windowed
from v76pure_road_report import compare, impulse_pairs, pack
from v76res_eval import near

REF = Path("reference/rl-v76/pure")


def exposure(root, out):
    with gzip.open(root / "course.jsonl.gz", "rt") as f:
        course = [json.loads(line) for line in f]
    assert len(course) == BANKS
    counts, events, errors = [], [], []
    for bank, b in enumerate(course):
        assert b == dict(bank=bank, level=min(1., bank/RAMP), specs=plan(bank))
        specs = {r["seed"]: r for r in b["specs"]}
        rows = read(root / f"episodes-{bank:03d}.tsv.gz")
        for r in rows:
            s = specs[int(r["seed"])]
            assert r["task"] == s["task"] and r["kind"] == s["kind"] and r["group"] == s["group"]
            if r["group"] not in ("slope", "edge", "disturbance"):
                continue
            mu = s.get("friction", ["nominal"])
            events.append(dict(speed=s["speed"], grade=s.get("grade"), length=s.get("length"),
                               mm=s.get("mm"), side=s.get("side"), sharp=s.get("sharp"),
                               mu=mu[int(r["episode"]) % len(mu)], **r))
        values = read(root / f"values-{bank:03d}.tsv")
        for group, n in QUOTA.items():
            g = [r for r in rows if r["group"] == group]
            fails = sum(r["end"] not in ("time", "bank") for r in g)
            steps = sum(int(r["steps"]) for r in g)
            assert steps == n * 6400 and len({r["seed"] for r in g}) == n
            counts.append(dict(
                bank=bank, level=b["level"], group=group, lanes=n, steps=steps,
                attempts=len(g), failed=fails, complete=sum(r["end"] == "time" for r in g),
                full_window=sum(int(r["event_steps"]) == 40 for r in g),
                hold128=sum(bool(r["mm128"]) for r in g),
                **{k: sum(int(r[k]) for r in g) for k in (
                    "entered", "front", "loaded_entry", "unloaded", "landed", "air_ms_l", "air_ms_r",
                    "slope_stop", "parking_16_40", "turn_entry", "fast", "fast_brake", "restart",
                    "full_turn", "pushed", "park_steps")}))
            v = [a for a in values if a["group"] == group]
            def total(k):
                return sum(float(a[k]) for a in v)
            assert total("n") == steps and total("failures") == fails
            bias = total("err") / steps
            var = total("target2")/steps - (total("target")/steps)**2
            mse = total("err2")/steps
            errors.append(dict(bank=bank, group=group, n=steps, bias=bias, rms=np.sqrt(mse),
                               ev=1-(mse-bias**2)/var if var > 1e-6 else None, failures=fails,
                               terminal_bias=total("terminal_error")/fails if fails else None))
    table(out/"coverage.tsv", counts)
    table(out/"events.tsv", events)
    table(out/"value.tsv", errors)
    return counts


def monitors(root, out):
    snapshots, events, roads = [], [], []
    for i in CHECKS:
        folder = root / f"batch-{i:04d}"
        p = folder / "development"
        if i == LAST:
            p = root.parent / "joint-roads"
        current = [x for x in read(p/"roads.tsv") if x["half"] == "False" and x["id"].count("/") == 1]
        assert len(current) == 96
        roads.extend(dict(batch=i, **r) for r in current)
        flat = next(x for x in read(folder/"monitor/summary.tsv") if x["arm"] == "ema")
        probe = read(p/"events.tsv")
        events.extend(dict(batch=i, **r) for r in probe)
        speed = [float(r["speed2"]) for r in probe if r["category"] == "grade" and r["speed2"]]
        for r in read(p/"summary.tsv"):
            if r["half"] != "False":
                continue
            snapshots.append(dict(batch=i, **r, park=flat["park"], max_mm=flat["max_mm"],
                                  fast=flat["fast"], speed=flat["speed"], slope_n=len(speed),
                                  slope_mae=np.mean(speed) if speed else None))
    table(out/"road-screen.tsv", snapshots)
    table(out/"response.tsv", events)
    save(out/"development.tsv", roads)


def expand(src, folder, name):
    folder.mkdir()
    with gzip.open(src, "rb") as f, (folder/name).open("xb") as out:
        shutil.copyfileobj(f, out)


def pairs(d, out):
    source = d / "joint-roads"
    with tempfile.TemporaryDirectory(dir=d) as temp:
        tmp = Path(temp)
        expand(REF/"flat/scores.tsv.gz", tmp/"flat", "scores.tsv")
        table(out/"flat-paired.tsv", paired(tmp/"flat", d/"final"))
        for tag, file in [("1a", "road/1a-scores.tsv.gz"), ("1b-r", "road-r/1b-scores.tsv.gz"),
                          ("res", "road-res/1b-scores.tsv.gz"), ("mpc", None)]:
            if file:
                expand(REF/file, tmp/tag, "roads.tsv")
            old = tmp/tag if file else REF/"road-res"
            changes, both = compare(old, source, fixed_mpc=not file)
            table(out/f"vs-{tag}.tsv", changes)
            table(out/f"shared-{tag}.tsv", both)


def report(d, out):
    out.mkdir()
    root = d/"train"
    config = json.loads((root/"config.json").read_text())
    final = root / f"batch-{LAST:04d}"
    assert config["stage"] == "joint" and config["steps"] == LAST and config["stream"] == 0
    assert (root/"initial.npy").read_bytes() == (REF/"flat/initial.npy").read_bytes()
    w = np.load(final/"ema.npy")
    updates = read(root/"updates.tsv")
    assert len(updates) == LAST
    for b, row in enumerate(updates, 1):
        assert int(row["batch"]) == b and int(row["all_n"]) == 6144
        assert float(row["chassis_ratio_error"]) <= 2e-4
        assert all(float(row[k]) <= cap+1e-6 for k, cap in zip(("common", "diff"), limits(b)))
    windows = windowed(updates, 250)
    table(out/"windows.tsv", windows)
    counts = exposure(root, out)
    assert sum(r["failed"] for r in counts) == sum(r["failures"] for r in windows)
    archive_screen(root, out, LAST, (100, 250))
    save(d/"joint-roads/events.tsv", diagnostics(w))
    monitors(root, out)
    pairs(d, out)
    base = np.load(REF/"flat/ema.npy")
    table(out/"impulses.tsv", impulse_pairs({"1a": base, "joint": w}))
    table(out/"fast.tsv", fast_windows(root, LAST) + fast_windows(root, LAST, True))
    table(out/"neighbors.tsv", near(w, "joint", 16))
    save(out/"long.tsv", diagnostics(w, workers=16, grid=True))
    shutil.copyfile(d/"grid-base.tsv", out/"long-1a.tsv")
    shutil.copyfile(d/"diag-base/events.tsv", out/"response-1a.tsv")
    for name in ("config.json", "elapsed.txt", "course.jsonl.gz", "first-failure.npz"):
        shutil.copyfile(root/name, out/name)
    for name in ("ema.npy", "raw.npy"):
        shutil.copyfile(final/name, out/name)
    for stage, folder, file, n in (("flat", "final", "scores", 1312), ("joint", "joint-roads", "roads", 296),
                                   ("raw", "raw-roads", "roads", 296)):
        shutil.copyfile(d/folder/"summary.tsv", out/f"{stage}.tsv")
        src = d/folder/f"{file}.tsv"
        assert len(read(src)) == n
        pack(src, out/f"{stage}-scores.tsv.gz")
        if stage != "raw":
            for f in (d/folder).glob("ema-0-*.npz"):
                if stage == "joint" or "M3_" in f.name or "park_" in f.name:
                    shutil.copyfile(f, out/f.name)
    for name, n in (("slopes", 160), ("turns", 960)):
        src = d/"extra"/f"{name}.tsv"
        assert len(read(src)) == n
        pack(src, out/f"{name}.tsv.gz")
    pack(root/"updates.tsv", out/"updates.tsv.gz")
    for tag in ("events", "development", "probes", "neighbors"):
        src = out/f"{tag}.tsv"
        pack(src, out/f"{tag}.tsv.gz")
        src.unlink()
    flat = [r for r in read(out/"flat.tsv") if r["arm"] == "ema"]
    roads = read(out/"joint.tsv")
    assert len(flat) == 2 and len(roads) == 4
    advance = all(r["advance"] == "True" for r in flat) and all(r["road_ok"] == "True" for r in roads)
    from v76joint_plot import plot
    plot(out, out/"curves.png")
    print("steps", sum(r["steps"] for r in counts), "advance", advance)
    with (out/"SHA256SUMS").open("x") as f:
        for p in sorted(out.iterdir()):
            if p.name != "SHA256SUMS":
                print(hashlib.sha256(p.read_bytes()).hexdigest(), " "+p.name, file=f)


if __name__ == "__main__":
    report(*(Path(a) for a in sys.argv[1:]))
