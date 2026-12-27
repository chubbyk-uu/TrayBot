"""同一组指令切换地面或去掉转向，只用于诊断，不参与正式评分。"""

import argparse
from pathlib import Path

import numpy as np
from v8_archive import save
from v8_pad import REF
from v8_stop import parent
from v8_turns import measure, validation
from v76pure_sample import Sampler, metrics


def diagnose(tray, half, terrain, turn, failures):
    specs = validation(half)
    for spec in specs:
        if not terrain:
            spec["kind"] = "flat"
        if not turn:
            spec["knots"] = [[t, v, 0] for t, v, w in spec["knots"]]
    rows = Sampler(specs).collect(parent(8050), tray, count=800)
    for s, r in zip(specs, rows, strict=True):
        u = measure(s, r)
        m = metrics(r)
        live = m["episode"] == m["episode"][0]
        # Check whether speed reverses while a forward reference is still present.
        backward = live & (m["ref_v"] > 0.1) & (m["v"] < 0)
        if turn and terrain and u["end"] != "time":
            # Retain the last two seconds, including a shortened physical terminal step.
            fields = (
                "raw_v",
                "raw_w",
                "ref_v",
                "ref_w",
                "v",
                "yaw",
                "x",
                "y",
                "pitch",
                "roll",
                "ball_peak",
                "wheel_peak",
                "deck_peak",
                "contact_l",
                "contact_r",
            )
            times = np.cumsum(m["dt"], dtype=np.float64)
            for i in np.flatnonzero(live)[-100:]:
                failures.append(
                    {
                        "seed": s["seed"],
                        "half": half,
                        "t": round(times[i], 4),
                        **{k: float(m[k][i]) for k in fields},
                    }
                )
        yield dict(
            terrain=terrain,
            steer=turn,
            back_ms=round(1000 * float(m["dt"][backward].sum())),
            max_pitch=float(np.rad2deg(abs(m["pitch"][live]).max())),
            max_roll=float(np.rad2deg(abs(m["roll"][live]).max())),
            max_lateral_m=float(abs(m["y"][live] - (10 if terrain else 0)).max()),
            **u,
        )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    args = p.parse_args()
    w = np.load(REF / "pad/ema-1700.npy")
    rows, failures = [], []
    for half in (False, True):
        for terrain in (False, True):
            for turn in (False, True):
                data = list(diagnose(w, half, terrain, turn, failures))
                rows.extend(data)
                print(
                    half,
                    terrain,
                    turn,
                    sum(r["end"] == "time" for r in data),
                    sum(r["back_ms"] > 0 for r in data),
                    max(r["back_ms"] for r in data),
                    round(max(r["max_lateral_m"] for r in data), 2),
                )
    save(args.out, rows)
    save(args.out.with_name("terminal.tsv.gz"), failures)
