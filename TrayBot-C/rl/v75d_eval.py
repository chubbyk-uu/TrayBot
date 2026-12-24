"""V7.5-D 只评末批 EMA，按 V7.5.3 的同场清单复核。消融不参与选模。"""

import gzip
import json
import sys
from pathlib import Path

import numpy as np
import torch
from e6 import REF, check, digest, normalize, read, write
from v5 import batches
from v72_diagnose import parked_spectrum, trace_windows
from v72_gate import gate
from v72_train import stationary
from v74 import WORLD, engine
from v74_compare import pad_check
from v74_eval import compare, manual
from v75c_eval import PREVIOUS, road_pairs
from v75d import BASE, EXTRA, MEMORY
from v75d_course import BUDGET, HORIZON, LANES, SEED
from v753_eval import study
from v753_roads import roads


def diagnose(out, w, sim):
    """同一模型分别遮住一类新信号，保留无修改与 V7.5.3 的逐场核对。"""
    with gzip.open(REF / "rl-v7/transitions/plan.jsonl.gz", "rt") as f:
        plan = [json.loads(line) for line in f][15:]
    ref = {p["id"]: p for p in read(out / "roads/pairs.tsv") if p["half"] == "False"}
    rows = []
    for label, remove in [
        ("old", slice(None)),
        ("new", slice(0)),
        ("no_speed", slice(0, 2)),
        ("no_heading", slice(2, 4)),
        ("no_force_yaw", slice(4, 8)),
    ]:
        weights = w.copy()
        weights[-256 * EXTRA :].reshape(256, EXTRA)[:, remove] = 0
        for group in batches(plan):
            cases = list(map(normalize, group))
            scores, data = sim(cases, weights)
            for s, c, m, x in zip(cases, group, scores, data, strict=True):
                key = c["id"]
                if label in ("old", "new"):
                    check(
                        m["end"] == ref[key][label + "_end"]
                        and m["ball_peak_mm"] == float(ref[key][label + "_peak"]),
                        key,
                    )
                n = m["counts"]["physics"]
                err = x[4499 : min(5800, n) - 1, 0].astype(float) - s["speed"]
                if len(err):
                    check(abs(np.abs(err).mean() - m["speed_mae"]) < 1e-6, key)
                # Fixed subwindows to distinguish a transient push from constant bias.
                # Only report complete windows, and never replace the native MAE.
                parts = {}
                for name, lo, hi in (
                    ("before", 0, 500),
                    ("impact", 500, 700),
                    ("recovery", 700, 1300),
                ):
                    e = err[lo:hi]
                    parts[name + "_mae"] = (
                        np.abs(e).mean() if len(e) == hi - lo else None
                    )
                    parts[name + "_signed"] = e.mean() if len(e) == hi - lo else None
                rows.append(
                    {
                        "arm": label,
                        "id": key,
                        "speed": s["speed"],
                        "end": m["end"],
                        "duration": m["duration_s"],
                        "passed": m["pass"],
                        "signed": err.mean() if len(err) else None,
                        "mae": m["speed_mae"],
                        "yaw": m["yaw_mae"],
                        "rms": m["ball_rms_mm"],
                        "peak": m["ball_peak_mm"],
                        **parts,
                        "max_y": np.max(np.abs(x[:n, 4])),
                    }
                )
    write(out / "diagnostic.tsv", rows)


def evaluate(src, out):
    torch.set_num_threads(1)
    cfg = json.loads((src / "config.json").read_text())
    check(
        cfg["version"] == "7.5-D"
        and cfg["seed"] == SEED
        and cfg["steps"] == BUDGET * LANES * HORIZON
        and cfg["batches"] == BUDGET
        and cfg["features"] == MEMORY
        and cfg["parent"] == digest(BASE)
        and cfg["actor"] == digest(src / "actor.npy"),
        "unexpected model or budget",
    )
    old, w = np.load(BASE), np.load(src / "actor.npy")
    check(
        np.isfinite(w).all() and len(w) == len(old) + 256 * EXTRA, "invalid projection"
    )
    np.testing.assert_array_equal(old, w[: len(old)])
    compare_frozen(src, out, old, w, MEMORY, "v75d")
    diagnose(out, w, engine(MEMORY))


def compare_frozen(src, out, old, w, flags, label):
    sim = engine(flags)
    out.mkdir()
    roads(out / "roads", [("park", src)], evaluate=sim)
    road_pairs(out / "roads", ("park",))
    folder = out / "park"
    gate(src / "actor.npy", folder, evaluate=sim)
    write(
        folder / "stand.tsv",
        [r for h in (False, True) for r in stationary(w, h, evaluate=sim)],
    )
    trace_windows(src, folder, folder)
    parked_spectrum(src, folder, folder, evaluate=sim)
    manual(src, folder, flags, label)
    compare(folder, PREVIOUS)
    pad_check(["753", label.removeprefix("v")], [old, w], [WORLD, flags], out)
    study(out / "extended", [("park", w)], flags=flags, evaluate=sim)


if __name__ == "__main__":
    evaluate(*map(Path, sys.argv[1:]))
