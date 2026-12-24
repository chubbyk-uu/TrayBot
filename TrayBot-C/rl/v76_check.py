"""复测 V7.5-F 的云台动作范围，并用同输入比较固定球和自由球。"""

from argparse import ArgumentParser
from pathlib import Path

import numpy as np
import torch
from e6 import write
from test_v75e import cases
from test_v76 import probe
from v74 import engine
from v75f import RAPID, SCALE, pack


def metrics(dt, target, rate, torque):
    goal = np.abs(np.rad2deg(target))
    effort = np.abs(torque).max(axis=1)
    high = np.flatnonzero(effort >= 2)
    lengths = [len(r) for r in np.split(high, np.flatnonzero(np.diff(high) > 1) + 1)]
    return {
        "pitch_deg": goal[:, 0].max(),
        "roll_deg": goal[:, 1].max(),
        "rate_rad_s": np.abs(rate).max(),
        "torque_Nm": effort.max(),
        "high_frac": len(high) / len(goal),
        "high_ms": dt * max(lengths),
    }


def baseline(out):
    plans = cases()
    rows = []
    policy = pack(scale=SCALE)
    for half in (False, True):
        specs = [
            {"test": "M3", "kind": "flat", "speed": 3.0, "yaw": 0.6, "seed": 760000000},
            {
                "test": "M3",
                "kind": "flat",
                "speed": 3.0,
                "maneuver": "brake",
                "seed": 760000001,
            },
            {"test": "stand", "kind": "flat", "speed": 1.2, "seed": 760000002},
        ]
        specs.extend(plans[k] for k in (5, 15, 17))
        reports, data = engine(RAPID)(
            [dict(s, half=half, servo_trace=True) for s in specs], policy
        )
        k = 1 + half
        windows = [
            ("start", 0, 2000, 4600),
            ("cruise", 0, 4900, 5800),
            ("turn", 0, 6000, 9000),
            ("brake", 1, 11000, 14500),
            ("park", 2, 8000, 16000),
        ]
        for i in range(3, len(specs)):
            a = (
                np.flatnonzero(
                    data[i, : reports[i]["counts"]["physics"], 3]
                    >= specs[i]["start"] - 0.25
                )[0]
                // k
            )
            windows.append((specs[i]["kind"], i, a, a + 1200))
        for name, i, a, b in windows:
            assert reports[i]["counts"]["physics"] >= k * b
            x = data[i, k * a : k * b]
            # Joint angles (rad) are post-step. Forward differences use pairs within the window.
            rates = np.diff(x[:, 6:8].astype(float), axis=0) * 1000 * k
            rows.append(
                dict(
                    mode=name,
                    seed=specs[i]["seed"],
                    dt_ms=1 / k,
                    start_ms=a,
                    end_ms=b,
                    **metrics(1 / k, x[:, 32:34], rates, x[:, 42:44]),
                )
            )
    write(out / "reference.tsv", rows)


def compare(out):
    rows = []
    for half in (False, True):
        dt = 1 / (1 + half)
        for label, axis, amount in [
            ("level", 0, 0.0),
            ("drive", 0, 0.18),
            ("pitch", 4, 0.18),
            ("roll", 5, 0.18),
            ("small", 4, 0.04),
        ]:
            schedule = np.zeros((20, 6), "f")
            schedule[1:4, axis] = amount
            arms = []
            for fixed in (True, False):
                x, end = probe(schedule, fixed, half)
                assert end == "time"
                arms.append(x)
                peak = np.abs(x).max(axis=0)
                rows.append(
                    dict(
                        mode=label,
                        dt_ms=dt,
                        fixed=fixed,
                        end=end,
                        **metrics(dt, x[:, 3:5], x[:, 15:17], x[:, 11:13]),
                        body_pitch_deg=np.rad2deg(peak[19]),
                        body_roll_deg=np.rad2deg(peak[20]),
                        wheel_rad_s=max(peak[13:15]),
                        split_N=np.max(abs(x[:, 31] - x[:, 32])),
                        world_pitch_deg=np.rad2deg(peak[17]),
                        world_roll_deg=np.rad2deg(peak[18]),
                        ball_mm=1000 * peak[23],
                    )
                )
                if fixed:
                    assert peak[23] < 1e-10
                if label == "roll":
                    assert rows[-1]["split_N"] > 1 and peak[20] > 1e-5
                if label == "drive":
                    assert peak[17] > 0.001
            fixed, free = arms
            start = int(20 / dt)
            np.testing.assert_allclose(
                fixed[:start, 1:23], free[:start, 1:23], atol=1e-9
            )
            if label != "level":
                assert np.abs(fixed[:, 1:23] - free[:, 1:23]).max() > 0.001
                assert (
                    np.argmax(
                        (np.abs(fixed[:, 13:23] - free[:, 13:23]) > 1e-8).any(axis=1)
                    )
                    == start
                )
            np.savez_compressed(
                out / f"{label}-{int(half)}.npz", fixed=fixed, free=free
            )
    write(out / "coupling.tsv", rows)


def profiles(out):
    # Smooth single-lobe pulses sampled at 50 Hz. Return to level within the window.
    rows = []
    for half in (False, True):
        for axis in (0, 1):
            for degrees, ticks in (
                (0.4, 18),
                (2.0, 18),
                (6.0, 18),
                (0.0, 70),
                (12.0, 50),
                (12.0, 60),
                (-12.0, 60),
                (12.0, 70),
                (12.0, 18),
                (12.0, 8),
                (18.0, 6),
                (22.0, 6),
            ):
                schedule = np.zeros((max(22, ticks + 3), 6), "f")
                schedule[1 : ticks + 1, 4 + axis] = (
                    np.deg2rad(degrees)
                    * np.sin(np.pi * np.arange(1, ticks + 1) / ticks) ** 2
                )
                x, end = probe(schedule, True, half)
                if end != "time":
                    np.savez_compressed(
                        out / f"failure-{int(half)}-{axis}-{degrees}-{ticks}.npz",
                        trace=x,
                        schedule=schedule,
                    )
                    assert ticks >= 60 and end == "tilt"
                rows.append(
                    dict(
                        axis=("pitch", "roll")[axis],
                        dt_ms=1 / (1 + half),
                        amplitude=degrees,
                        end=end,
                        elapsed_ms=len(x) / (1 + half),
                        lean_deg=np.rad2deg(x[:, 28].max()),
                        width_ms=ticks * 20,
                        **metrics(1 / (1 + half), x[:, 3:5], x[:, 15:17], x[:, 11:13]),
                    )
                )
    write(out / "pulses.tsv", rows)


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("out", type=Path)
    out = parser.parse_args().out
    out.mkdir()
    torch.manual_seed(760000000)
    compare(out)
    profiles(out)
    baseline(out)
