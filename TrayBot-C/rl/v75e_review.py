"""Reconstruct the development changes with the same velocity window and no new training."""

import sys
from pathlib import Path

import numpy as np
from e6 import REF, check, read, write
from test_v75e import cases
from v74 import engine
from v75d import MEMORY
from v75e import FEATURES


def review(out):
    out.mkdir()
    shocks = []
    pushes = []
    for name, src, flags in (
        ("D", REF / "rl-v75d", MEMORY),
        ("E", REF / "rl-v75e/e4", FEATURES),
    ):
        w = np.load(src / "actor.npy")
        scores = read(src / "roads/scores.tsv")
        for h in (False, True):
            k = 1 + int(h)
            plan = [
                dict(s, half=h, servo_trace=True)
                for s in cases()
                if "push_x_Ns" in s.get("challenge", {})
                or s["kind"] in ("step", "groove")
            ]
            metrics, data = engine(flags)(plan, w)
            for c, m, a in zip(plan, metrics, data, strict=True):
                key = f"{c['kind']}/{c['seed']}"
                ref = next(r for r in scores if r["half"] == str(h) and r["id"] == key)
                check(
                    float(ref["peak"]) == m["ball_peak_mm"] and ref["end"] == m["end"],
                    key,
                )
                x = a[: m["counts"]["physics"]].astype(float)
                common = {
                    "arm": name,
                    "half": h,
                    "id": key,
                    "end": m["end"],
                    "passed": m["pass"],
                    "peak": m["ball_peak_mm"],
                    "mae": m["speed_mae"],
                }
                if c["kind"] == "flat":
                    err = x[4500 * k - 1 : 5800 * k - 1, 0] - c["speed"]
                    check(abs(abs(err).mean() - m["speed_mae"]) < 1e-6, key)
                    parts = {}
                    for label, lo, hi in (
                        ("before", 0, 500),
                        ("impact", 500, 700),
                        ("recovery", 700, 1300),
                    ):
                        e = err[lo * k : hi * k]
                        parts[label] = np.mean(abs(e))
                        parts[label + "_signed"] = np.mean(e)
                    pushes.append({**common, **parts})
                    continue
                i = np.flatnonzero(x[:, 3] >= c["start"] - 0.25)[0]
                # Compare the same distance before the nominal leading edge. Do not
                # count a missing or late physical sample as good recovery.
                j = min(i + 1200 * k, len(x))
                y = x[i:j]
                shocks.append(
                    {
                        **common,
                        "approach_v": x[i, 0],
                        "approach_y": x[i, 4],
                        "max_y": abs(x[:, 4]).max(),
                        "peak_time": (np.argmax(x[:, 8]) + 1) / k / 1000,
                        "window_ms": len(y) / k,
                        "unload_ms": np.sum(np.min(y[:, 12:14], axis=1) == 0) / k,
                        "roll_ref_deg": np.degrees(abs(y[:, 33]).max()),
                        "max_yaw": abs(y[:, 1]).max(),
                        "max_lean": y[:, 2].max(),
                        "wheel_sat": np.mean(y[:, 24]),
                    }
                )
                if c["seed"] in (160000005, 160000015, 160000017):
                    np.savez_compressed(
                        out / f"{name}-{c['seed']}-{int(h)}.npz",
                        trace=y[:: 5 * k].astype("f"),
                    )
    write(out / "impulse.tsv", pushes)
    write(out / "edges.tsv", shocks)


if __name__ == "__main__":
    review(Path(sys.argv[1]))
