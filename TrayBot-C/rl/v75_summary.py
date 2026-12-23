"""Two servo frames × two training rewards. Require identical formal cases and budgets."""

import json
import sys
from pathlib import Path

import numpy as np
from e6 import REF, check, digest, read, write


def summarize(root, out):
    arms = [
        ("V7.4", REF / "rl-v74/stage2", 3, False),
        ("V7.4-B", REF / "rl-v74b/stage2", 3, True),
        ("V7.5-world", root / "world", 35, False),
        ("V7.5", root / "stage2", 35, True),
    ]
    plans = {}
    summary = []
    for arm, folder, features, wide in arms:
        cfg = json.loads((folder / "config.json").read_text())
        first = root if features == 35 else REF / "rl-v74"
        check(cfg["previous"] == digest(first / "stage1/actor.npy"), arm)
        check(
            cfg["features"] == features and cfg.get("wide", False) == wide and not cfg["shaping"],
            arm,
        )
        check(cfg["grid"] and cfg["seed"] == 450000000 and cfg["steps"] == 30001152, arm)
        for half in ("False", "True"):

            def table(name):
                return [r for r in read(folder / (name + ".tsv")) if r["half"] == half]

            cases = table("scores")
            manual = table("manual")
            plan = [(r["id"], r["target"], r["ref_yaw"]) for r in cases] + [
                r["case"] for r in manual
            ]
            check(
                plans.setdefault(half, plan) == plan and len(cases) == 69 and len(manual) == 25, arm
            )
            fast = [r for r in cases if r["group"] == "M3" and float(r["target"]) == 3]
            check(len(fast) == 10, arm)
            std = [r for r in manual if r["sport"] == "False" and r["case"] != "pad"]
            sport = [r for r in manual if r["sport"] == "True"]
            (park,) = table("park")

            def passes(rows):
                return sum(r["passed"] == "True" for r in rows)

            def metric(key, fn):
                # Do not substitute short failed trajectories for full-length runs.
                if all(r["end"] == "time" for r in fast):
                    return fn([float(r[key]) for r in fast])

            summary.append(
                dict(
                    arm=arm,
                    half=half,
                    **{
                        g: passes([r for r in cases if r["group"] == g])
                        for g in ["M3", "brake", "slalom"]
                    },
                    early=sum(r["end"] != "time" for r in cases),
                    fast=passes(fast),
                    fast_rms_mm=metric("rms", np.mean),
                    fast_worst_peak_mm=metric("peak", max),
                    fast_speed_mae=metric("speed", np.mean),
                    fast_yaw_mae=metric("yaw", np.mean),
                    fast_worst_speed=metric("speed", max),
                    fast_worst_yaw=metric("yaw", max),
                    net_mm=park["net_mm"],
                    pitch_deg=park["pitch_deg"],
                    roll_deg=park["roll_deg"],
                    standard=passes(std),
                    sport=passes(sport),
                    sport_complete=sum(r["end"] == "time" for r in sport),
                    standard_torque30_100=max(float(r["torque3"]) for r in std),
                )
            )
    write(out, summary)


if __name__ == "__main__":
    summarize(*map(Path, sys.argv[1:]))
