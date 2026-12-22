"""驻车诊断。只使用原始驾驶指令和冻结权重，真值仅用于事后计分。"""

from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import sys

import numpy as np
from e6 import REF, write, weights, check
from manual import run, bands
from v4 import load
from student import HIDDEN, INPUTS, CHANNELS, FRAMES

HOME = REF / "rl-v41"


def stick():
    a = np.loadtxt(HOME / "idle/inputs.csv", delimiter=",", skiprows=1)
    check(np.all(a[:, 2] == 0) and np.all(np.diff(a[:, 0]) >= 0), "invalid commands")
    # The live window closed at 127.923 seconds. Only complete outer ticks here.
    idx = np.searchsorted(a[:, 0], np.arange(12792) * 10000, side="right") - 1
    return np.ascontiguousarray(np.where(idx[:, None] >= 0, a[idx, 3:5], 0.0))


def change(w, group, factor):
    out = w.copy()
    layer = out[: HIDDEN * INPUTS].reshape(HIDDEN, INPUTS)
    cols = {
        "position": [19, 20],
        "velocity": [21, 22],
        "all": [19, 20, 21, 22],
        "memory": [],
        "rate": [11, 12],
        "gyro": [30, 31],
        "force": [16, 17],
        "prev": [28, 29],
    }[group]
    ix = [j * CHANNELS + k for j in range(FRAMES) for k in cols]
    if group in ("memory", "all", "position"):
        ix.extend([275, 276, 282, 283])
    layer[:, ix] *= factor
    return out


def measure(x):
    q = np.rad2deg(x[:, :2])
    q -= q.mean(0)
    a = np.std(q, 0)
    pp = np.ptp(q, axis=0)
    r = np.linalg.norm(x[:, 2:4], axis=1) * 1000
    return dict(
        pitch=a[0],
        roll=a[1],
        pp_p=pp[0],
        pp_r=pp[1],
        low=bands(q)[1],
        mid=bands(q)[2],
        high=bands(q)[3],
        ball=np.sqrt(np.mean(r * r)),
        peak=r.max(),
        drift=np.linalg.norm(x[-1, 10:12] - x[0, 10:12]) * 1000,
        torque=bands(x[:, 16:18])[3],
    )


def sample(job):
    mode, policy, half, case = job
    cmd = stick() if case == "pad" else np.zeros((3500, 2))
    c = dict(id=case, sport=False, arena=True, seed=0)
    m, x, _ = run(c, policy, half, cmd, enhanced=True)
    done = m["end"] == "time"
    if done:
        check(not np.any(x[-24000:, 8:10]), "not at rest")
    return dict(
        arm=mode,
        half=half,
        case=case,
        end=m["end"],
        full_peak=m["ball_peak_mm"],
        **(measure(x[-24000:]) if done else {}),
        seconds=m["duration_s"],
    )


def diagnose(out):
    out.mkdir()
    w = load(HOME / "start/start-3.npz")
    models = {"original": ("student", w), "mpc21": ("mpc21", weights("mpc21"))}
    jobs = [(k, v, h, c) for h in (False, True) for c in ("idle", "pad") for k, v in models.items()]
    with ThreadPoolExecutor(16) as pool:
        rows = list(pool.map(sample, jobs))
        write(out / "base.tsv", rows)
        check(abs(rows[2]["full_peak"] - 92.459213873424) < 1.0e-7, "gamepad replay")
        ab = [
            (f"{g}-{s}", ("student", change(w, g, s)), False, "idle")
            for g in ("position", "memory", "velocity", "all", "rate", "gyro", "force", "prev")
            for s in (0.0, 0.5, 0.8, 1.2)
        ]
        write(out / "ablation.tsv", [rows[0]] + list(pool.map(sample, ab)))


if __name__ == "__main__":
    diagnose(Path(sys.argv[1]))
