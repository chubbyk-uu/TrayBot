"""固定球平地过程表与末批复核。中间批次只作诊断。"""

import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, write
from v76r import center
from v761_eval import PROFILES, actor, make_plan, simulate
from v761c_park import slopes
from v761c_speed import run


def screen(path, out):
    w, offsets = center(np.load(path))

    def one(c):
        name, spec, _ = c
        m, x = simulate(w, spec)
        park = name.startswith("park/")
        ok = m["end"] == "time"
        fast = name.startswith("M3/") and spec["speed"] == 3
        return {
            "id": name,
            "end": m["end"],
            "seconds": m["duration_s"],
            "passed": ok
            and (
                np.linalg.norm(x[-1, 10:12]) < 0.01
                and np.rad2deg(x[19::20, 0][-1200:].std()) < 0.2
                if park
                else m["pass"]
            ),
            "speed": m["speed_mae"] if fast and ok else None,
            "launch": np.abs(x[1999:4499, 6] - x[1999:4499, 8]).mean()
            if fast and ok
            else None,
            "net_mm": 1000 * np.linalg.norm(x[-1, 10:12]) if park else None,
        }

    cases = [
        c
        for c in make_plan()
        if c[0].split("/")[0] in ("M3", "brake", "slalom", "park")
        and c[1].get("profile", "level") == "level"
    ]
    check(len(cases) == 87, "screen plan")
    with ThreadPoolExecutor(6) as pool:
        rows = list(pool.map(one, cases))
    motion = rows[:69]
    parks = rows[69:]
    check(all(r["id"].startswith("park/") for r in parks), "park order")
    fast = [r for r in motion if r["speed"] is not None]
    result = {
        "batch": int(path.stem.split("-")[-1]),
        "flat": sum(r["passed"] for r in motion),
        "complete": sum(r["end"] == "time" for r in motion),
        "park": sum(r["passed"] for r in parks),
        "bias": max(abs(r["common"]) for r in offsets),
        "fast_complete": len(fast),
    }
    for key in ("launch", "speed"):
        result[key] = np.mean([r[key] for r in fast]) if len(fast) == 10 else None
    write(out, [result])
    print(result)


def response(w):
    # Subtraction is before tanh. Estimate the change after the action map too.
    model = actor(w[:-1])
    for height in range(630, 1031, 50):
        for density in (0, 1):
            g = slopes(model, height, density)
            scale = 1 / np.cosh(g["mu"] / 2) ** 2
            yield {
                "height": height,
                "density": density,
                **g,
                "raw_rate_slope": 6 * scale * g["rate"],
                "centered_rate_slope": 6 * g["rate"],
                "raw_pitch_slope": 6 * scale * g["pitch"] / 0.15,
                "centered_pitch_slope": 6 * g["pitch"] / 0.15,
                "relative_change": 1 / scale - 1,
            }


def review(folder):
    w = np.load(folder / "gate/actor.npy")
    np.testing.assert_array_equal(w, center(np.load(folder / "train/ema.npy"))[0])
    write(folder / "response.tsv", list(response(w)))
    run(folder / "gate/actor.npy", folder / "fast.tsv", candidate="R")

    def load(path):
        with path.open() as f:
            return list(csv.DictReader(f, delimiter="\t"))

    s = load(folder / "gate/scores.tsv")
    check(len(s) == 1312, "evaluation size")
    fast = load(folder / "fast.tsv")
    result = []
    for h in ("False", "True"):
        rows = [r for r in s if r["arm"] == "park" and r["half"] == h]

        def count(groups, n, profile="level", rows=rows):
            cases = [
                r for r in rows if r["group"] in groups and r["profile"] == profile
            ]
            check(len(cases) == n, groups)
            return sum(r["passed"] == "True" for r in cases)

        flats = {p: count(("M3", "brake", "slalom"), 69, p) for p in PROFILES}
        goals = {"park": 18, "standard": 20, "push": 2, "restart": 6}
        groups = {g: count((g,), n) for g, n in goals.items()}
        metrics = {}
        for arm in ("1b", "R"):
            cases = [r for r in fast if r["arm"] == arm and r["half"] == h]
            check(len(cases) == 10, "fast")
            for k in ("launch", "score", "late", "total"):
                metrics[f"{arm}_{k}"] = np.mean([float(r[k]) for r in cases])
        good = (
            all(n == 69 for n in flats.values())
            and groups == goals
            and metrics["R_score"] <= 0.020
            and all(metrics[f"R_{k}"] < metrics[f"1b_{k}"] for k in ("launch", "total"))
        )
        result.append(dict(half=h, **flats, **groups, **metrics, advance=good))
    write(folder / "decision.tsv", result)
    print("advance" if all(r["advance"] for r in result) else "hold")


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("folder", type=Path)
    cli.add_argument("--batch", type=int)
    a = cli.parse_args()
    if a.batch:
        screen(
            a.folder / f"train/actor-{a.batch}.npy", a.folder / f"screen-{a.batch}.tsv"
        )
    else:
        review(a.folder)
