"""Use the frozen V7.2 scoring windows. Report paired gains and regressions separately."""

import sys
from pathlib import Path

import numpy as np
from e6 import check, read, write
from v7 import ROOT
from v72_diagnose import parked_spectrum, trace_windows
from v72_gate import gate
from v73 import evaluate


def run(source, out):
    gate(source / "actor.npy", out, evaluate=evaluate)
    trace_windows(source, out, out)
    parked_spectrum(source, out, out, evaluate=evaluate)
    old = read(ROOT / "reference/rl-v72/stage2/scores.tsv")
    new = read(out / "scores.tsv")
    pairs = []
    for a, b in zip(old, new, strict=True):
        check(all(a[k] == b[k] for k in ("id", "half", "target", "ref_yaw")), b)
        kind = a["group"] if a["group"] != "M3" else "M3-" + a["target"]
        pairs.append((kind, a, b))
    table = []
    for half in ("False", "True"):
        for group in sorted({q[0] for q in pairs}):
            sub = [(a, b) for k, a, b in pairs if k == group and a["half"] == half]
            common = [(a, b) for a, b in sub if a["passed"] == b["passed"] == "True"]
            both = [(a, b) for a, b in sub if a["end"] == b["end"] == "time"]
            stats = {
                "half": half,
                "group": group,
                "n": len(sub),
                "gained": sum(a["passed"] == "False" and b["passed"] == "True" for a, b in sub),
                "lost": sum(a["passed"] == "True" and b["passed"] == "False" for a, b in sub),
                "finished_gain": sum(a["end"] != "time" and b["end"] == "time" for a, b in sub),
                "finished_loss": sum(a["end"] == "time" and b["end"] != "time" for a, b in sub),
            }
            for name, rows in [("passed", common), ("finished", both)]:
                stats[name] = len(rows)
                for field in ("speed", "yaw", "stop", "rms", "peak"):
                    for i, label in enumerate(("72", "73")):
                        stats[f"{name}_{field}_{label}"] = (
                            np.mean([float(pair[i][field]) for pair in rows]) if rows else "NA"
                        )
            table.append(stats)
    write(out / "paired.tsv", table)
    rest = []
    for half in (0, 1):
        x = np.load(out / f"park-{half}.npz")["trace"]
        for start in range(0, len(x), 400):
            z = x[start : start + 400].astype(float)
            rest.append(
                {
                    "half": half,
                    "start_s": start / 50,
                    "samples": len(z),
                    "pitch": np.rad2deg(z[:, 6].std()),
                    "roll": np.rad2deg(z[:, 7].std()),
                    "pitch_goal": np.rad2deg(z[:, 20].std()),
                    "roll_goal": np.rad2deg(z[:, 21].std()),
                    "ball_rms": np.sqrt(np.mean(z[:, 8] ** 2)),
                    "max_mm": np.linalg.norm(z[:, 3:5], axis=-1).max() * 1000,
                }
            )
    write(out / "rest.tsv", rest)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:3]))
