"""复查冻结模型的驻车样本覆盖，分解高速响应。仅用于诊断，不参与训练和选模。"""

import gzip
import json
import sys
from pathlib import Path

import numpy as np
from e6 import check, digest, read, write
from v72 import FLOOR, START, M, evaluate, lanes, pool


def occupancy(source, out):
    stage = json.loads((source / "config.json").read_text())["stage"]
    path = source / "updates.tsv"
    with path.open() if path.exists() else gzip.open(source / "updates.tsv.gz", "rt") as f:
        info = np.genfromtxt(f, names=True, delimiter="\t")[-1]
    last = [info[k] for k in ("common", "diff", "pitch", "roll")]
    noise = np.random.default_rng(325000000).standard_normal((24, 800, 4), dtype="f")
    cases = lanes(stage, 325000000)
    for c in cases:
        c["task"] = 0
    w = np.load(source / "actor.npy")
    rows = []
    for label, std in [("mean", [0.0] * 4), ("floor", FLOOR), ("last", last), ("start", START)]:
        # Use cold starts even for Stage 2. A fresh pool starts every lane at episode 1.
        b = pool(cases).rollout(w, noise * np.array(std, "f"), stage, 1.0, 800, False)
        locked = b[..., 159] > 0
        check(not locked[:, 0].any(), "unexpected initial latch")
        # Ignore any post-failure resets in this diagnostic.
        ended = b[..., M + 1] > 1
        valid = (np.cumsum(ended, axis=1) - ended) == 0
        rows.append(
            {
                "policy": label,
                "locked_episodes": (locked & valid).any(1).sum(),
                "locked_fraction": locked[valid].mean(),
                "mean_speed": b[..., M + 5][valid].mean(),
                "n_gt_5cm": (abs(b[..., 150][valid] * 0.15) > 0.05).sum(),
                "ends": ended.any(1).sum(),
            }
        )
    write(out / "lock.tsv", rows)


def parked_spectrum(source, gate, out, *, evaluate=evaluate):
    rows = []
    for r in read(gate / "park.tsv"):
        half = r["half"] == "True"
        hz = 2000 if half else 1000
        spec = {
            "kind": "flat",
            "test": "stand",
            "speed": 1.2,
            "seed": 150000000,
            "ms": 128000,
            "half": half,
        }
        result, data = evaluate([spec], np.load(source / "actor.npy"))
        check(result[0]["duration_s"] == float(r["duration"]), "parking duration")
        n = result[0]["counts"]["physics"]
        trace = data[0, :n].astype(float)
        check(np.isclose(np.linalg.norm(trace[-1, 3:5]) * 1000, float(r["net_mm"])), "parking displacement")
        if n < 24 * hz:
            continue
        for axis, column in [("pitch", 6), ("roll", 7)]:
            x = np.rad2deg(trace[-24 * hz :, column])
            sampled = x[hz // 50 - 1 :: hz // 50].std()
            check(np.isclose(sampled, float(r[axis + "_deg"])), "jitter")
            freq = np.fft.rfftfreq(len(x), 1 / hz)
            spectrum = np.fft.rfft(x - x.mean())
            band = (freq >= 30) & (freq <= 100)
            rows.append(
                {
                    "half": half,
                    "axis": axis,
                    "hz": hz,
                    "gate_deg": sampled,
                    "full_deg": x.std(),
                    "dominant_hz": freq[np.argmax(abs(spectrum))],
                    "rms30_100_deg": np.linalg.norm(spectrum[band]) * np.sqrt(2) / len(x),
                }
            )
    if rows:
        write(out / "spectrum.tsv", rows)


def trace_windows(source, gate, out):
    verdict = json.loads((gate / "verdict.json").read_text())
    check(len(verdict) == 2 and all(r["sha256"] == digest(source / "actor.npy") for r in verdict), "model")
    rows = []
    for r in read(gate / "scores.tsv"):
        if r["group"] != "M3" or float(r["target"]) != 3:
            continue
        name = r["id"].replace("/", "_") + ("-1" if r["half"] == "True" else "-0")
        x = np.load(gate / (name + ".npz"))["trace"].astype(float)
        for label, lo, hi in [
            ("launch", 200, 450),
            ("speed", 450, 580),
            ("turn", 700, 850),
            ("stop", 1500, 1600),
        ]:
            z = x[lo:hi]
            if not len(z):
                continue
            rows.append(
                {
                    "id": r["id"],
                    "half": r["half"],
                    "window": label,
                    "samples": len(z),
                    "v_start": z[0, 0],
                    "v_end": z[-1, 0],
                    "v_mean": z[:, 0].mean(),
                    "v_cmd": z[:, 9].mean(),
                    "yaw": z[:, 1].mean(),
                    "yaw_cmd": z[:, 10].mean(),
                    "max_tilt": z[:, 2].max(),
                    "peak_ball": z[:, 8].max(),
                    "common_goal": z[:, 18:20].mean(),
                    "common_torque": z[:, 22:24].mean(),
                    "max_torque": abs(z[:, 22:24]).max(),
                    "wheel_saturation": z[:, 24].mean(),
                }
            )
    write(out / "windows.tsv", rows)


if __name__ == "__main__":
    source, out = map(Path, sys.argv[1:3])
    out.mkdir()
    occupancy(source, out)
    if len(sys.argv) == 4:
        trace_windows(source, Path(sys.argv[3]), out)
        parked_spectrum(source, Path(sys.argv[3]), out)
