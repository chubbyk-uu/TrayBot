"""把训练目录压缩成可独立复核的曲线、课程、逐局记录、抽检和末批权重。"""

import argparse
import csv
import gzip
import hashlib
import io
import json
import shutil
from collections import defaultdict
from pathlib import Path

import numpy as np


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def seal(out):
    files = sorted(f for f in out.rglob("*") if f.is_file() and f.name != "SHA256SUMS")
    (out / "SHA256SUMS").write_text("".join(f"{sha(f)}  {f.relative_to(out)}\n" for f in files))


def read(path):
    op = gzip.open if path.suffix == ".gz" else open
    with op(path, "rt") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def save(path, rows):
    text = io.StringIO()
    fields = dict.fromkeys(k for r in rows for k in r)
    writer = csv.DictWriter(text, fields, delimiter="\t", lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    b = text.getvalue().encode()
    path.write_bytes(gzip.compress(b, mtime=0) if path.suffix == ".gz" else b)


def windows(rows, points):
    last = 0
    for j in points:
        sample = rows[last:j]
        if not sample:
            continue
        out = dict(start=last + 1, batch=j, count=len(sample))
        for k in (
            "sample_s",
            "learn_s",
            "sync_s",
            "copy_s",
            "speed",
            "yaw",
            "sat",
            "return_step",
            "parked",
            "mean_age",
            "fast",
            "alpha",
            "entropy",
            "h_target",
            "q",
            "td",
            "q_gap",
            "old_batches",
            "sigma_c",
            "sigma_d",
            "chassis_steps",
            "chassis_halves",
            "chassis_parked_kl",
            "ev",
        ):
            vals = [float(r[k]) for r in sample if r.get(k)]
            if vals:
                out[k] = float(np.mean(vals))
        for k in (
            "q_abs_max",
            "target_max",
            "td_max",
            "q_grad",
            "actor_grad",
            "chassis_ratio_error",
            "sat",
        ):
            vals = [float(r[k]) for r in sample if r.get(k)]
            if vals:
                out["max_" + k] = max(vals)
        out["failures"] = sum(int(r["failures"]) for r in sample)
        last = j
        yield out


def episodes(root, out):
    aggregates = defaultdict(lambda: defaultdict(int))
    lanes = {}
    with (root / "course.jsonl").open() as f:
        for line in f:
            item = json.loads(line)
            for lane in item["specs"]:
                lanes[str(lane["seed"])] = lane
    with gzip.GzipFile(out / "episodes.tsv.gz", "wb", mtime=0) as dst:
        for j, src in enumerate(sorted(root.glob("episodes-*.tsv.gz"))):
            with gzip.open(src, "rb") as f:
                if j:
                    f.readline()
                shutil.copyfileobj(f, dst)
            records = read(src)
            assert sum(int(r["steps"]) for r in records) == 307200
            for r in records:
                k = int(r["bank"])
                phase = "ramp" if k < 30 else ("full-start" if k < 37 else "full")
                a = aggregates[phase, r["group"], r["kind"]]
                a["episodes"] += 1
                a[r["end"]] += 1
                for field in (
                    "steps",
                    "entered",
                    "loaded_entry",
                    "pushed",
                    "park_steps",
                    "landed",
                    "fast",
                    "slope_stop",
                    "parking_16_40",
                    "fast_brake",
                    "restart",
                    "full_turn",
                ):
                    a[field] += int(r[field])
                a["full_window"] += int(int(r["event_steps"]) == 40)
                lane = lanes[r["seed"]]
                if lane.get("grade", 0) >= 18 and r["kind"] in ("uphill", "downhill"):
                    a["steep"] += 1
                    a["steep_arrived"] += int(r["entered"])
                if r["task"] == "low_grip":
                    fr = lane["friction"]
                    a["ice"] += int(fr[int(r["episode"]) % len(fr)] <= 0.10001)
    keys = (
        "steps",
        "episodes",
        "time",
        "tilt",
        "fallen",
        "off_map",
        "bank",
        "entered",
        "loaded_entry",
        "steep",
        "steep_arrived",
        "ice",
        "pushed",
        "full_window",
        "park_steps",
        "landed",
        "fast",
        "slope_stop",
        "parking_16_40",
        "fast_brake",
        "restart",
        "full_turn",
    )
    rows = []
    for (phase, group, kind), z in sorted(aggregates.items()):
        rows.append(dict(phase=phase, group=group, kind=kind, **{k: z[k] for k in keys}))
    save(out / "coverage.tsv", rows)


def reproduce(root, out):
    """Replay the last recorded screen in a new process, without resampling the training pool."""
    import torch
    from v7 import init
    from v8_sac import Twin
    from v8_screen import check

    cfg = json.loads((root / "config.json").read_text())
    init(cfg["seed"])
    path = sorted(root.glob("[0-9]*/screen.json"))[-1].parent
    ck = root / ("error.pt" if (root / "error.pt").exists() else "optimizer.pt")
    critic = None
    if cfg["method"] == "sac":
        state = torch.load(ck, map_location="cpu", weights_only=True)
        critic = Twin().cuda()
        critic.load_state_dict(state["q"])
    check(out, np.load(path / "ema.npy"), int(path.name), critic=critic)
    for name in ("probe.tsv", "flat.tsv", "road.tsv", "screen.json"):
        assert (path / name).read_bytes() == (out / name).read_bytes(), name
        print(sha(path / name), name)


def export(root, out):
    cfg = json.loads((root / "config.json").read_text())
    assert not cfg["smoke"]
    data = read(root / "updates.tsv")
    n = int(data[-1]["batch"])
    assert len(data) == n and int(data[-1]["steps"]) == n * 6144
    out.mkdir(parents=True)
    times = read(root / "time.tsv")
    files = sorted(root.glob("[0-9]*/screen.json"))
    checks = [json.loads(f.read_text()) for f in files]
    if checks:
        save(out / "screen.tsv.gz", checks)
        for name in ("flat", "road", "probe"):
            rows = []
            for f in files:
                if (f.parent / f"{name}.tsv").exists():
                    rows.extend(
                        dict(batch=int(f.parent.name), **r) for r in read(f.parent / f"{name}.tsv")
                    )
            if rows:
                save(out / f"{name}.tsv.gz", rows)
    points = sorted({int(c["batch"]) for c in checks} | {n})
    save(out / "windows.tsv.gz", list(windows(data, points)))
    episodes(root, out)
    for src in (
        "config.json",
        "time.tsv",
        "gpu.csv",
        "error.txt",
        "error.npz",
        "first-failure.npz",
        f"stage-{n}.json",
    ):
        if (root / src).exists():
            shutil.copyfile(root / src, out / src)
    for src in ("updates.tsv", "course.jsonl", "predictions.tsv", "context.json"):
        if (root / src).exists() and (root / src).stat().st_size:
            (out / (src + ".gz")).write_bytes(gzip.compress((root / src).read_bytes(), mtime=0))
    if (root / "error.txt").exists():
        result = {"stage": "stopped", "budget": n}
    else:
        assert n in (1850, 9750) and int(times[-1]["batch"]) == n
        for name in ("raw.npy", "ema.npy"):
            shutil.copyfile(root / name, out / name)
            assert (root / f"{n:05d}" / name).read_bytes() == (out / name).read_bytes()
        result = dict(stage="short" if n == 1850 else "full", budget=n, steps=n * 6144)
        for f in (1550, 1850):
            if (root / f"{f:05d}" / "fifo.json").exists():
                result[f"fifo_{f}"] = json.loads((root / f"{f:05d}" / "fifo.json").read_text())
    if times:
        result.update(times[-1])
    gpu = np.loadtxt(root / "gpu.csv", delimiter=",", ndmin=2)
    result.update(
        course_sha256=sha(root / "course.jsonl"),
        init_sha256=sha(root / "initial.npy"),
        gpu_mean=float(np.mean(gpu[:, 0])),
        gpu_p95=float(np.percentile(gpu[:, 0], 95)),
        system_vram_peak_mib=float(np.max(gpu[:, 1])),
        summed_s={
            k: sum(float(r[k]) for r in data) for k in ("sample_s", "learn_s", "copy_s", "sync_s")
        },
    )
    (out / "run.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    seal(out)
    print(json.dumps(result))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--reproduce", action="store_true")
    args = ap.parse_args()
    if args.reproduce:
        reproduce(args.root, args.out)
    else:
        export(args.root, args.out)
