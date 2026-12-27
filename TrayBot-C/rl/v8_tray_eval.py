"""同一个 8050 底盘，按原生开发集检查托盘、开机锁存及换盘前后得失。"""

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from v8_archive import read, save, seal, sha
from v8_baseline import fixed30, tray_weights
from v8_stop import parent
from v76tray_eval import cases, evaluate, simulate, summarize


def latch(job):
    drive, tray, half, case = job
    short = (case[0], dict(case[1], ms=400), None)
    m, x = simulate(drive, tray, half, short)
    # Each trace row is written after stepping. Row zero contains the decision at t=0.
    t = np.flatnonzero(x[:, 25])
    if not len(t) and m["end"] == "time":
        m, x = simulate(drive, tray, half, case)
        t = np.flatnonzero(x[:, 25])
    return {
        "id": case[0],
        "half": half,
        "ms": int(t[0]) if len(t) else None,
        "early": bool(len(t) and t[0] <= 180),
        "before_peak_rad": float(np.abs(x[:180, 22:24]).max()),
        "end": m["end"],
    }


def check(drive, tray, half, out):
    out.mkdir()
    specs = list(cases())
    with ThreadPoolExecutor(20) as pool:
        early = list(
            pool.map(latch, [(drive, tray, half, c) for c in specs if c[0].startswith("park/")])
        )
        rows = list(pool.map(evaluate, [(None, "ema", drive, tray, half, c) for c in specs]))
    assert len(early) == 18 and len(rows) == 193
    save(out / "latch.tsv", early)
    save(out / "free.tsv.gz", rows)
    report = summarize(rows, False)
    fixed = set(fixed30(half))
    shared = [r for r in rows if r["id"] in fixed and r["end"] == "time"]
    fast = [r for r in rows if r["group"] == "M3" and r["target"] == 3]
    park = [r for r in rows if r["group"] == "park"]
    report.update(
        start=sum(r["early"] for r in early),
        latched=sum(r["ms"] is not None for r in early),
        fast_mae=float(np.mean([r["speed"] for r in fast]))
        if all(r["speed"] is not None for r in fast)
        else None,
        worst_mm=max(r["net_mm"] for r in park),
        worst_pitch=max((r["pitch"] for r in park if r["pitch"] is not None), default=None),
        fixed_count=len(shared),
        fixed_rms=float(np.mean([r["rms"] for r in shared])) if len(shared) == 30 else None,
    )
    save(out / "summary.tsv", [report])
    return report


def rank(r):
    return (
        r["start"],
        sum(r[k] for k in ("motion", "park", "stand", "standard")),
        r["road"],
        r["road_complete"],
        r["fixed_count"],
        -(r["fixed_rms"] or float("inf")),
    )


def collapsed(j, result):
    # Missing the 180 ms promotion deadline is not loss of the latch.
    return j >= 1000 and not (result["complete"] and result["latched"])


def screen(out, j, drive, ema):
    result = check(drive, ema, False, out / f"eval-{j:04d}")
    path = out / "screens.jsonl"
    history = (
        [json.loads(s) for s in path.read_text().splitlines() if json.loads(s)["batch"] < j]
        if path.exists()
        else []
    )
    history.append(dict(batch=j, **result))
    path.write_text("".join(json.dumps(r, allow_nan=False, default=float) + "\n" for r in history))
    best = max(history, key=rank)
    if j == best["batch"]:
        dest = out / "best.pt"
        dest.unlink(missing_ok=True)
        dest.hardlink_to(out / "resume.pt")
    print("screen", j, result, "best", best["batch"], flush=True)
    collapse = collapsed(j, result)
    return collapse or len([r for r in history if r["batch"] > max(1200, best["batch"])]) >= 3


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--train", type=Path)
    a = p.parse_args()
    out = a.out
    out.mkdir()
    drive = parent(8050)
    if a.train:
        rows = [json.loads(s) for s in (a.train / "screens.jsonl").read_text().splitlines()]
        batch = max(rows, key=rank)["batch"]
        tray = np.load(a.train / f"ema-{batch:04d}.npy")
    else:
        batch = 0
        tray = tray_weights()[2]
    np.save(out / "tray.npy", tray)
    summary = []
    for half in (False, True):
        folder = out / str(int(half))
        s = check(drive, tray, half, folder)
        print(s, flush=True)
        summary.append(dict(batch=batch, **s))
        if a.train and not half:
            assert sha(folder / "free.tsv.gz") == sha(a.train / f"eval-{batch:04d}" / "free.tsv.gz")
        if not a.train:
            old = read(Path("reference/rl-v82screen/review/sac-8050/free.tsv.gz"))
            assert read(folder / "free.tsv.gz") == [r for r in old if r["half"] == str(half)]
    save(out / "summary.tsv", summary)
    seal(out)


if __name__ == "__main__":
    main()
