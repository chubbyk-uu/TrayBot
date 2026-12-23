"""Attribute the worst standard driving band to a time window and an actuator."""

import sys
from pathlib import Path

import numpy as np
from e6 import check, read, write
from manual import bands, commands, frozen
from v74 import WORLD
from v74_eval import replay


def diagnose(source, out):
    (c,) = [c for c in frozen() if c["id"] == "stick"]
    scores = {r["half"]: r for r in read(source / "manual.tsv") if r["case"] == "stick"}
    w = np.load(source / "actor.npy")
    rows = []
    terrain = []
    n = 4000
    win = np.hanning(n)
    hz = np.fft.rfftfreq(n, 0.001)
    mask = (hz >= 30) & (hz <= 100)
    for half in [False, True]:
        _, x = replay(c, w, WORLD, half, commands(c))
        check(len(x) == c["seconds"] * 1000, "incomplete stick")
        sub = []
        for i in range(0, len(x) - n + 1, 1000):
            z = x[i : i + n]
            u = z[:, 14:18]
            y = np.fft.rfft((u - u.mean(0)) * win[:, None], axis=0)[mask]
            p = 2 * abs(y) ** 2 / (n * win.dot(win))
            for j, key in enumerate(["left", "right", "pitch", "roll"]):
                sub.append(
                    dict(
                        half=half,
                        start=i / 1000,
                        axis=key,
                        rms=np.sqrt(p[:, j].sum()),
                        freq=hz[mask][p[:, j].argmax()],
                        max_v=abs(z[:, 6]).max(),
                        max_yaw=abs(z[:, 7]).max(),
                        angle_deg=np.degrees(z[:, 0:2].std(0)).max(),
                        peak_mm=np.linalg.norm(z[:, 2:4], axis=1).max() * 1000,
                        parked=z[:, 25].mean(),
                    )
                )
        worst = max(sub, key=lambda r: r["rms"])
        np.testing.assert_allclose(worst["rms"], float(scores[str(half)]["torque3"]), rtol=1e-6)
        rows.extend(sub)
        _, flat = replay(dict(c, arena=False), w, WORLD, half, commands(c))
        check(len(flat) == len(x), "incomplete flat control")
        first = int(worst["start"] * 1000)
        for name, path in [("arena", x), ("flat", flat)]:
            win_x = path[first : first + n]
            axis = ("left", "right", "pitch", "roll").index(worst["axis"])
            u = win_x[:, 14 + axis]
            k = np.argmax(abs(np.diff(u))) + 1
            terrain.append(
                dict(
                    half=half,
                    surface=name,
                    start=worst["start"],
                    peak_window_rms=bands(path[:, 14:18])[3],
                    same_window_rms=bands(win_x[:, 14:18])[3],
                    axis=worst["axis"],
                    largest_step_s=(first + k + 1) / 1000,
                    x=win_x[k, 10],
                    y=win_x[k, 11],
                    largest_step=abs(u[k] - u[k - 1]),
                    peak_nm=abs(u).max(),
                )
            )

    write(out, rows)
    write(out.with_suffix(".terrain.tsv"), terrain)


if __name__ == "__main__":
    diagnose(*map(Path, sys.argv[1:]))
