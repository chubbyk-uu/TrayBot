"""汇总 V8-4 的早停记录、同场配对得失和 830 mm 长驻车。"""

import argparse
import gzip
import hashlib
import io
import json
import shutil
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from v8_archive import read, save, seal, sha
from v8_stop import parent
from v8_tray_eval import select
from v76tray_eval import cases
from v76tray_idle import analyze


def paired(old, new):
    keys = ("id", "group", "half", "seed", "target")
    assert len(old) == len(new) == 193
    rows = []
    for before, after in zip(old, new, strict=True):
        assert all(before[k] == after[k] for k in keys)
        win = before["passed"] == "True", after["passed"] == "True"
        rows.append(
            dict(
                half=after["half"],
                id=after["id"],
                group=after["group"],
                win=int(win[1]) - int(win[0]),
                both=all(win),
                **{
                    name + "_" + k: r[k]
                    for name, r in [("old", before), ("new", after)]
                    for k in (
                        "end",
                        "passed",
                        "issues",
                        "seconds",
                        "rms",
                        "peak",
                        "speed",
                        "yaw",
                        "stop",
                        "net_mm",
                        "pitch",
                        "roll",
                    )
                },
            )
        )
    return rows


def aggregates(pairs):
    summary = []
    for group in sorted({r["group"] for r in pairs}):
        group_rows = [r for r in pairs if r["group"] == group]
        common = [r for r in group_rows if r["both"]]
        for arm in ("old", "new"):

            def avg(key, common=common, arm=arm):
                numbers = [float(r[arm + "_" + key]) for r in common if r[arm + "_" + key]]
                if numbers:
                    return float(np.mean(numbers))

            summary.append(
                {
                    "half": pairs[0]["half"],
                    "group": group,
                    "arm": arm,
                    "n": len(group_rows),
                    "passed": sum(r[arm + "_passed"] == "True" for r in group_rows),
                    "complete": sum(r[arm + "_end"] == "time" for r in group_rows),
                    "common": len(common),
                    "rms": avg("rms"),
                    "peak": avg("peak"),
                    "speed": avg("speed"),
                    "yaw": avg("yaw"),
                    "stop": avg("stop"),
                }
            )
    return summary


def archive(root, out):
    train = root / "train"
    out.mkdir()

    def load(file):
        return list(map(json.loads, (train / file).read_text().splitlines()))

    updates = load("updates.jsonl")
    screens = load("screens.jsonl")
    best = select(screens)["batch"]
    end = load("done.json")[0]
    assert updates[-1]["batch"] == end["batch"] == screens[-1]["batch"]
    assert sha(train / f"ema-{best:04d}.npy") == sha(root / "new/tray.npy")
    shutil.copytree(root / "new", out / "new")
    for file in ["config.json", "done.json", "last.npy"]:
        shutil.copyfile(train / file, out / file)
    (out / "course.jsonl.gz").write_bytes(
        gzip.compress((train / "course.jsonl").read_bytes(), mtime=0)
    )
    save(out / "updates.tsv.gz", updates)
    checks = out / "checks"
    checks.mkdir()
    for r in screens:
        j = r["batch"]
        folder = train / f"eval-{j:04d}"
        records = folder / "lock_full.tsv"
        locks = read(records if records.exists() else folder / "latch.tsv")
        r["latched"] = sum(bool(item["ms"]) for item in locks)
        assert r["start"] == sum(item["early"] == "True" for item in locks)
        save(checks / f"{j:04d}-latch.tsv", locks)
        if (folder / "stops.tsv").exists():
            shutil.copyfile(folder / "stops.tsv", checks / f"{j:04d}-stops.tsv")
        shutil.copyfile(folder / "free.tsv.gz", checks / f"{j:04d}-free.tsv.gz")
        extra = root / f"half-{j}"
        if extra.exists():
            shutil.copytree(extra, checks / f"{j:04d}-half")
            if j != best and j != end["batch"]:
                shutil.copyfile(train / f"ema-{j:04d}.npy", checks / f"{j:04d}.npy")
    for name in (
        "diag500.tsv",
        "diag1000.tsv",
        "diag1500.tsv",
        "diag2000.tsv",
        "diag3000.tsv",
        "probe.tsv",
        "startup.tsv.gz",
        "bench.tsv",
    ):
        if (root / name).exists():
            shutil.copyfile(root / name, out / name)
    save(out / "screens.tsv", screens)
    windows = []
    prev = 0
    for check in screens:
        j = check["batch"]
        window = updates[prev:j]
        stats = {}
        for k in (
            "sample_s",
            "learn_s",
            "fail",
            "latched",
            "age_max",
            "ball_mm",
            "trace1",
            "trace2",
            "actor_clip",
            "q_clip",
            "alpha_quiet",
            "alpha_drive",
            "action_95",
            "q",
            "td",
        ):
            stats[k] = np.mean([r[k] for r in window if k in r])
        windows.append(dict(start=prev + 1, until=j, **stats))
        prev = j
    save(out / "windows.tsv", windows)
    pairs = []
    summary = []
    w = parent(8050)
    stand = next(c for c in cases() if c[0] == "park/830-fixed_mass")
    jobs = []
    for h in (False, True):

        def rows(arm, h=h):
            return read(root / arm / str(int(h)) / "free.tsv.gz")

        p = paired(rows("old"), rows("new"))
        summary.extend(aggregates(p))
        pairs.extend(p)
        jobs.extend((w, root / arm / "tray.npy", arm, h, stand) for arm in ("old", "new"))
    save(out / "pairs.tsv.gz", pairs)
    save(out / "common.tsv.gz", summary)
    with ThreadPoolExecutor(4) as pool:
        save(out / "idle.tsv.gz", [r for job in pool.map(analyze, jobs) for r in job])
    buffer = io.BytesIO()
    np.save(buffer, w)
    # A resume timestamp is saved just before evaluation at the boundary.
    excluded = 0.0
    if (train / "1500.json").exists():
        excluded = load("1500.json")[0]["elapsed"] - updates[1499]["elapsed"]
    costs = {
        "best": best,
        "batches": end["batch"],
        "steps": end["batch"] * 6144,
        "elapsed": end["elapsed"] + excluded,
        "resumed_eval_s": excluded,
        "capture_s": sum(r["sample_s"] for r in updates),
        "update_s": sum(r["learn_s"] for r in updates),
        "drive_sha256": hashlib.sha256(buffer.getvalue()).hexdigest(),
        "weights_sha256": sha(out / "new/tray.npy"),
        "peak_bytes": end["peak"],
    }
    (out / "cost.json").write_text(json.dumps(costs, indent=2) + "\n")
    seal(out)
    print(costs)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    archive(a.root, a.out)
