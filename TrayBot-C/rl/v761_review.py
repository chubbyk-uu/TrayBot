"""底盘检查点趋势和云台输入敏感度。所有测试均关闭探索。"""

import json
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import torch
import v76_native as native
from e6 import ROOT, check, read, write
from e6_special import fixtures
from v761_eval import actor, simulate


def sensitivity(w):
    seed = 780000000
    batch = native.ChassisPool(str(ROOT), seed).rollout(
        6500, w, np.zeros((48, 800, 2), "f")
    )
    # Keep all six measured frames. The two wheel-rate features were centered
    # on the current shaped reference, so add it back only for the motor audit.
    b = batch[:, 10::5].reshape(-1, batch.shape[-1])
    b = b[b[:, 2 * native.state + 4 + 10] > 10]
    x = b[:, :134].astype(float)
    cfg = json.loads((ROOT / "hardware.json").read_text())["d250"]
    rate = 10 * x[:, 4:6] + b[:, 134 + 8, None] / cfg["wheel_radius"]
    motor = cfg["wheel_motor"]
    rpm = np.abs(rate) * 30 / np.pi
    factor = np.clip(
        (motor["no_load_rpm"] - rpm) / (motor["no_load_rpm"] - motor["knee_rpm"]), 0, 1
    )
    net = actor(w)

    @torch.no_grad()
    def response(z):
        y = np.tanh(0.5 * net(torch.from_numpy(z)).numpy())
        goal = np.clip(rate + 12 * y @ np.array([[1, 1], [-1, 1]]), -42, 42)
        delta = goal - rate
        modes = 0.5 * delta @ np.array([[1, -1], [1, 1]])
        cap = motor["continuous"] * np.where(delta * rate > 0, factor, 1.0)
        return modes, np.clip(delta, -cap, cap), abs(delta) > cap

    base, tau, sat = response(x)
    t = 0.18 - 0.02 * np.array([0, 1, 2, 4, 7, 10])
    rows = []
    for pulse in (False, True):
        for axis in (0, 1):
            for sign in (-1, 1):
                z = x.copy()
                a = sign * np.deg2rad(2 if pulse else 0.5)
                if pulse:
                    phase = np.maximum(0, t) * np.pi / 0.36
                    z[:, 6 + axis : 114 : 19] += a * np.sin(phase) ** 2 / 0.15
                    z[:, 8 + axis : 114 : 19] += (
                        a * np.pi / 0.36 * np.sin(2 * phase) / 3
                    )
                else:
                    z[:, 6 + axis : 114 : 19] += a / 0.15
                mu, u, clipped = response(z)
                changes = abs(mu - base)
                row = {
                    "profile": "pulse" if pulse else "offset",
                    "axis": "roll" if axis else "pitch",
                    "sign": sign,
                    "n": len(x),
                    "new_sat": ((~sat) & clipped).any(1).sum(),
                }
                for k, q in (
                    ("common", changes[:, 0]),
                    ("diff", changes[:, 1]),
                    ("Nm", abs(u - tau).max(1)),
                ):
                    for label, value in zip(
                        ("p50", "p99", "max"),
                        np.quantile(q, [0.5, 0.99, 1.0]),
                        strict=True,
                    ):
                        row[f"{k}_{label}"] = value
                rows.append(row)
    return rows


def pulses(w):
    rows = []
    for base in read(ROOT / "reference/rl-v76/phase0/pulses.tsv"):
        axis = int(base["axis"] == "roll")
        ticks = int(base["width_ms"]) // 20
        amp = float(base["amplitude"])
        half = float(base["dt_ms"]) == 0.5
        # Identical reference up to 2 s, then continue standing for recovery.
        spec = {
            "kind": "flat",
            "speed": 1.2,
            "seed": 760000000,
            "half": half,
            "stand": True,
        }
        z = np.zeros((500, 6), "f")
        z[1 : ticks + 1, 4 + axis] = (
            np.deg2rad(amp) * np.sin(np.pi * np.arange(1, ticks + 1) / ticks) ** 2
        )
        x, end = native.probe(
            str(ROOT), json.dumps(spec), w, np.zeros(0, "f"), z, True, True
        )
        window = max(22, ticks + 3) * 20 * (1 + half)
        rows.append(
            {
                "axis": base["axis"],
                "amplitude": amp,
                "width_ms": ticks * 20,
                "half": half,
                "original_end": base["end"],
                "original_lean": base["lean_deg"],
                "same_window_lean": np.rad2deg(x[:window, 28].max()),
                "end": end,
                "seconds": len(x) * 0.001 / (1 + half),
                "lean": np.rad2deg(x[:, 28].max()),
                "max_wheel": abs(x[:, 9:11]).max(),
                "max_deck": abs(x[:, 11:13]).max(),
                "stop": abs(x[-1000 * (1 + half) :, 21]).mean()
                if end == "time"
                else None,
            }
        )
    return rows


def diagnose(w, out):
    # Preserve both official scores. Extend only the stop diagnostic.
    from manual import commands, frozen
    from v41_idle import stick

    rows = []
    sport = commands(next(c for c in frozen() if c["id"] == "sport-log"))
    for half in (False, True):
        for name, cmd in (
            ("sport-log", np.pad(sport, ((0, 600), (0, 0)))),
            ("pad-arena", stick()),
        ):
            arena = name == "pad-arena"
            spec = {
                "kind": "flat",
                "speed": 1.2,
                "seed": 0,
                "sport": not arena,
                "arena": arena,
                "half": half,
            }
            m, x = simulate(w, spec, cmd)
            path = out / f"park-{int(half)}-level-manual_{name}.npz"
            if path.exists():
                old = np.load(path)["trace"]
                np.testing.assert_array_equal(old, x[::10][: len(old)].astype("f"))
            if arena:
                idx = len(x)
            else:
                idx = 90000
                check(m["end"] == "time", "extended sport")
            for i in range(idx - 2000, idx if arena else len(x), 200):
                a = x[i : i + 200]
                rows.append(
                    {
                        "id": name,
                        "half": half,
                        "start_s": i / 1000,
                        "x": a[-1, 10],
                        "y": a[-1, 11],
                        "v": a[:, 6].mean(),
                        "ref": a[:, 8].mean(),
                        "pitch": np.rad2deg(a[-1, 13]),
                        "lean": np.rad2deg(a[-1, 12]),
                        "wheel_nm": abs(a[:, 14:16]).max(),
                    }
                )
            if not arena:
                print(
                    "sport",
                    half,
                    "last second actual/reference",
                    *abs(x[89000:90000, [6, 8]]).mean(0),
                    "first ms of sustained stop",
                    np.flatnonzero(abs(x[:, 6]) > 0.05)[-1] + 1,
                    "last second extended",
                    abs(x[-1000:, 6]).mean(),
                )
    write(out / "tails.tsv", rows)


def monitor(source, out):
    fast = [
        c for c in fixtures() if c["id"].startswith("M3/") and c["spec"]["speed"] == 3
    ]
    flat = {
        "kind": "flat",
        "test": "stand",
        "speed": 1.2,
        "ms": 128000,
        "seed": 150000000,
    }
    plan = fast + [{"id": "park", "spec": flat}]

    def one(job):
        i, c = job
        w = np.load(source / f"actor-{i}.npy")
        m, x = simulate(w, c["spec"])
        parked = c["id"] == "park"
        return {
            "batch": i,
            "id": c["id"],
            "end": m["end"],
            "seconds": m["duration_s"],
            "passed": m["pass"] if not parked else None,
            "speed": m["speed_mae"],
            "yaw": m["yaw_mae"],
            "stop": m["stop_mae"],
            "tilt": m["max_tilt_deg"],
            "net_mm": 1000 * np.linalg.norm(x[-1, 10:12]) if parked else None,
        }

    with ThreadPoolExecutor(12) as pool:
        rows = list(
            pool.map(one, [(i, c) for i in [200, *range(500, 6501, 500)] for c in plan])
        )
    write(out / "screen.tsv", rows, [k for k in rows[0] if k != "tilt"] + ["tilt"])
    check(
        np.array_equal(np.load(source / "ema.npy"), np.load(source / "actor-6500.npy")),
        "last batch",
    )
    w = np.load(out / "actor.npy")
    write(out / "sensitivity.tsv", sensitivity(w))
    write(out / "pulses.tsv", pulses(w))
    diagnose(w, out)


if __name__ == "__main__":
    monitor(*map(Path, sys.argv[1:]))
