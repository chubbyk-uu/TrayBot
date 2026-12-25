"""固定球关探索复测。始终使用整形航向，无驻车权重补偿。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np
from e6 import write
from v761_eval import PROFILES, evaluate, make_plan
from v76pure_sample import CHASSIS


def save(path, rows):
    write(path, rows, list(dict.fromkeys(k for r in rows for k in r)))


def monitor(case):
    name, spec, _ = case
    group = name.split("/")[0]
    return (
        group in ("park", "push", "restart")
        or (group == "brake" and spec["profile"] == "reverse")
        or (group == "M3" and spec["profile"] == "level" and spec["speed"] == 3)
    )


def summary(rows):
    def select(group, profile=None):
        return [r for r in rows if r["group"] == group and (not profile or r["profile"] == profile)]

    park = select("park")
    push = select("push")
    fast = [r for r in select("M3", "level") if r["target"] == 3]
    passed = lambda a: sum(r["passed"] for r in a)
    assert len(park) == 18 and len(fast) == 10 and len(push) == 2
    fast_ok = sum(r["end"] == "time" for r in fast)
    result = dict(
        arm=rows[0]["arm"], half=rows[0]["half"], cases=len(rows),
        park=passed(park), park_completed=sum(r["end"] == "time" for r in park),
        max_mm=max(r["net_mm"] for r in park),
        pitch_deg=max((r["pitch"] for r in park if r["end"] == "time"), default=None),
        roll_deg=max((r["roll"] for r in park if r["end"] == "time"), default=None),
        push=passed(push),
        return10=sum(r["passed"] and r["locked_before_push"] and r["latched_mm"] < 10 for r in push),
        restart=passed(select("restart")), reverse_brake=passed(select("brake", "reverse")),
        fast=passed(fast), fast_complete=fast_ok,
        **{k: np.mean([r[k] for r in fast]) if fast_ok == 10 else None
           for k in ("speed", "yaw", "launch", "moving")},
    )
    if len(rows) == 328:
        for profile in PROFILES:
            motion = [r for r in rows if r["profile"] == profile and r["group"] in ("M3", "slalom", "brake")]
            assert len(motion) == 69
            result[profile] = passed(motion)
        for key in ("standard", "sport", "pad", "pad-arena"):
            result[key] = passed(select(key))
        result["advance"] = (
            all(result[p] == 69 for p in PROFILES) and result["park"] == 18
            and result["restart"] == 6 and result["standard"] == 20
            and fast_ok == 10 and result["speed"] <= 0.020
        )
    return result


def run(source, out, full=False):
    out.mkdir()
    cases = [c for c in make_plan() if full or monitor(c)]
    assert len(cases) == (328 if full else 49)
    scores, results = [], []
    with ThreadPoolExecutor(16) as pool:
        for arm in ("ema", "raw"):
            w = np.load(source / f"{arm}.npy")
            if w.shape != (CHASSIS,) or not np.isfinite(w).all():
                raise ValueError("expected finite unmarked chassis weights")
            for half in ((False, True) if full else (False,)):
                jobs = [(out if full else None, arm, w, half, c) for c in cases]
                rows = list(pool.map(partial(evaluate, pure=True), jobs))
                scores.extend(rows)
                results.append(summary(rows))
    save(out / "scores.tsv", scores)
    save(out / "summary.tsv", results)
    return results


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("source", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--full", action="store_true")
    args = cli.parse_args()
    for row in run(args.source, args.out, args.full):
        print(row)
