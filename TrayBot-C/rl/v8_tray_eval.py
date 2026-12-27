"""同一个 8050 底盘，按原生开发集检查托盘、开机锁存及换盘前后得失。"""

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np
from v8_archive import read, save, seal, sha
from v8_baseline import fixed30, tray_weights
from v8_stop import parent
from v76tray_eval import cases, evaluate, summarize

PROTOCOL = 2
BASIC = {"motion": 69, "stand": 24, "park": 18, "standard": 20, "restart": 6, "push": 2, "pad": 1}


def parking(case, x):
    # One row per ms at both step sizes. The latch in row k belongs to t=k ms.
    name, _, cmd = case
    if name.startswith("park/"):
        t = np.flatnonzero(x[:, 25])
        ms = int(t[0]) if len(t) else None
        dist = 1000 * np.linalg.norm(x[:, 10:12], axis=1)
        return {
            "ms": ms,
            "early": ms is not None and ms <= 180,
            "held": ms is not None and bool(x[ms:, 25].all()),
            "before_peak_rad": float(np.abs(x[:180, 22:24]).max()),
            "pre_mm": float(dist[:ms].max(initial=0)),
            "first_s_mm": float(dist[:1000].max()),
            "peak_mm": float(dist.max()),
        }
    if not name.startswith("restart/"):
        return None
    # Commands arrive every 10 ms. A run cut short still owes all three stops.
    moving = np.any(cmd != 0, axis=1)
    edges = 10 * np.flatnonzero(np.diff(moving, prepend=False, append=False))
    stops = []
    for i, (start, stop) in enumerate(edges.reshape(-1, 2)):
        until = edges[2 * i + 2] if 2 * i + 2 < len(edges) else 10 * len(cmd)
        a = x[stop:until]
        t = np.flatnonzero(a[:, 25])
        ms = int(t[0]) if len(t) else None
        unlocked = np.flatnonzero(x[start:stop, 25] == 0)
        stops.append(
            {
                "cycle": i + 1,
                "stop_ms": int(stop),
                "lock_ms": ms,
                "unlock_ms": int(unlocked[0]) if len(unlocked) else None,
                "held": ms is not None and len(x) >= until and bool(a[ms:, 25].all()),
                "last24_mm": float(1000 * np.linalg.norm(a[-1, 10:12] - a[-24000, 10:12]))
                if len(a) >= 24000
                else None,
            }
        )
    return stops


def start_safe(r):
    # Keep the existing 10 mm parking budget even if the vehicle later rolls back.
    return r["held"] and r["end"] == "time" and max(r["first_s_mm"], r["pre_mm"]) < 10


def check(drive, tray, half, out, *, protocol=PROTOCOL):
    out.mkdir()
    jobs = [(None, "ema", drive, tray, half, c) for c in cases()]
    with ThreadPoolExecutor(20) as pool:
        results = list(pool.map(partial(evaluate, trace_summary=parking), jobs))
    rows = [r for r, _ in results]
    early = [
        dict(id=r["id"], half=half, end=r["end"], **detail)
        for r, detail in results
        if r["group"] == "park"
    ]
    stops = [
        dict(id=r["id"], half=half, end=r["end"], **item)
        for r, detail in results
        if r["group"] == "restart"
        for item in detail
    ]
    assert len(early) == len(stops) == 18 and len(rows) == 193
    save(out / "stops.tsv", stops)
    save(out / "latch.tsv", early)
    save(out / "free.tsv.gz", rows)
    report = summarize(rows, False)
    # V7.6 "proceed" only checks the flat course and one 830 mm car.
    report["flat_ok"] = report.pop("proceed")
    fixed = set(fixed30(half))
    shared = [r for r in rows if r["id"] in fixed and r["end"] == "time"]
    fast = [r for r in rows if r["group"] == "M3" and r["target"] == 3]
    park = [r for r in rows if r["group"] == "park"]
    arena = next(r for r in rows if r["group"] == "pad-arena")
    report.update(
        protocol=protocol,
        start_safe=sum(map(start_safe, early)),
        last_lock_ms=max((r["ms"] for r in early if r["held"]), default=None),
        first_s_mm=max(r["first_s_mm"] for r in early),
        peak_mm=max(r["peak_mm"] for r in early),
        relocked=sum(
            r["held"] and r["unlock_ms"] is not None and r["unlock_ms"] < 20 for r in stops
        ),
        arena_complete=arena["end"] == "time",
        sport_complete=sum(r["end"] == "time" for r in rows if r["group"] == "sport"),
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
    report["basic_ok"] = basic_ok(report)
    save(out / "summary.tsv", [report])
    return report


def basic_ok(r):
    return all(r[k] == n for k, n in BASIC.items()) and r["start_safe"] == r["relocked"] == 18


def legacy_rank(r):
    return (
        r["start"],
        sum(r[k] for k in ("motion", "park", "stand", "standard")),
        r["road"],
        r["road_complete"],
        r["fixed_count"],
        -(r["fixed_rms"] or float("inf")),
    )


def rank(r):
    # Sport is a separate stress test. A failed standard replay must stay visible.
    return (
        basic_ok(r),
        sum(r[k] for k in BASIC),
        r["start_safe"] + r["relocked"],
        r["arena_complete"],
        r["pad-arena"],
        r["road_complete"],
        r["road"],
        r["fixed_count"],
        -r["fixed_rms"] if r["fixed_rms"] is not None else -float("inf"),
    )


def select(rows):
    versions = {r.get("protocol", 1) for r in rows}
    if versions == {1}:
        return max(rows, key=legacy_rank)
    if versions != {PROTOCOL}:
        raise ValueError(f"不能混用选模规则 {versions}")
    return max(rows, key=rank)


def collapsed(j, result):
    # Missing the earliest possible latch is not loss of the latch.
    return j >= 1000 and not (result["complete"] and result["latched"])


def screen(out, j, drive, ema, protocol=PROTOCOL):
    result = check(drive, ema, False, out / f"eval-{j:04d}", protocol=protocol)
    path = out / "screens.jsonl"
    history = (
        [json.loads(s) for s in path.read_text().splitlines() if json.loads(s)["batch"] < j]
        if path.exists()
        else []
    )
    history.append(dict(batch=j, **result))
    best = select(history)
    path.write_text("".join(json.dumps(r, allow_nan=False, default=float) + "\n" for r in history))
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
    protocol = PROTOCOL
    if a.train:
        rows = [json.loads(s) for s in (a.train / "screens.jsonl").read_text().splitlines()]
        best = select(rows)
        batch = best["batch"]
        protocol = best.get("protocol", 1)
        tray = np.load(a.train / f"ema-{batch:04d}.npy")
    else:
        batch = 0
        tray = tray_weights()[2]
    np.save(out / "tray.npy", tray)
    summary = []
    for half in (False, True):
        folder = out / str(int(half))
        s = check(drive, tray, half, folder, protocol=protocol)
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
