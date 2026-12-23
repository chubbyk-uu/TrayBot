"""Compare only training-development probes. Do not use the formal M3 plan here."""

import json
import sys
from pathlib import Path
import numpy as np
from e6 import check, read, write
from v74 import engine


def probe(source):
    cfg = json.loads((source / "config.json").read_text())
    check(cfg["grid"] and cfg["updates"] == 500 and cfg["seed"] == 450000000, cfg)
    cases = [
        dict(
            kind="flat",
            speed=speed,
            seed=461000000 + 10 * j + 2 * i + k,
            height=height,
            mode=mode,
            maneuver=move,
            yaw=yaw,
        )
        for j, (speed, move, yaw) in enumerate(
            [(2.85, "turn", -0.55), (3.0, "straight", 0.0), (2.9, "brake", 0.0)]
        )
        for i, height in enumerate((630, 730, 830, 930, 1030))
        for k, mode in enumerate(("fixed_mass", "linear_density"))
    ]
    evaluate = engine(cfg["features"])
    w = np.load(source / "actor.npy")
    rows = []
    for start in (0, 15):
        subset = cases[start : start + 15]
        reports, _ = evaluate(subset, w)
        for case, m in zip(subset, reports, strict=True):
            rows.append(
                dict(
                    arm=source.name,
                    **case,
                    passed=m["pass"],
                    end=m["end"],
                    seconds=m["duration_s"],
                    speed_mae=m["speed_mae"],
                    yaw_mae=m["yaw_mae"],
                    stop=m["stop_mae"],
                    rms=m["ball_rms_mm"],
                    peak=m["ball_peak_mm"],
                )
            )
    dev = read(source / "screen.tsv")[-1]
    summary = dict(
        arm=source.name,
        dev=dev["passed"],
        stand=dev["stand"],
        park_s=dev["park_s"],
        net_mm=dev["net_mm"],
        pitch=dev["pitch"],
        roll=dev["roll"],
        passed=sum(r["passed"] for r in rows),
        early=sum(r["end"] != "time" for r in rows),
    )
    for key in ("rms", "peak", "speed_mae", "yaw_mae", "stop"):
        vals = [r[key] for r in rows if r[key] is not None]
        summary[key] = np.mean(vals) if vals else ""
        summary[key + "_max"] = max(vals) if vals else ""
    return rows, summary


if __name__ == "__main__":
    root = Path(sys.argv[1])
    native = sys.argv[2:] == ["--native"]
    check(native or len(sys.argv) == 2, "usage: v74b_pilot.py directory [--native]")
    records, table = [], []
    for arm in (("grid", "B2native") if native else ("B0", "B1", "B2", "B3")):
        rows, summary = probe(root / arm)
        records.extend(rows)
        table.append(summary)
    write(root / ("nativeprobe.tsv" if native else "probes.tsv"), records)
    write(root / ("nativesummary.tsv" if native else "summary.tsv"), table)
