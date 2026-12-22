"""对照静止时的反馈幅度，保留起步、停车和再次起步的真实轨迹。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import numpy as np
from e6 import write, check
from v4 import load
from v41_idle import HOME, stick, measure
from manual import run


def trial(job):
    name, cmd, arena, path, half, gain = job
    c = dict(id=name, sport=False, arena=arena, seed=0)
    m, x, _ = run(c, ("student", load(path)), half, cmd, enhanced=True, rest=gain)
    passed = m["end"] == "time"
    n = min(24000, len(cmd) * 10 - 8000)
    if passed:
        check(not np.any(x[-n:, 8:10]), "not at rest")
    return dict(
        arm=path.stem,
        case=name,
        half=half,
        position=gain[0],
        velocity=gain[1],
        end=m["end"],
        full_peak=m["ball_peak_mm"],
        **(measure(x[-n:]) if passed else {}),
        seconds=m["duration_s"],
    )


def sweep(path):
    cmd = np.zeros((2400, 2))
    cmd[150:420] = [0.65, 0.48]
    cmd[420:530] = [-0.2, -0.3]
    model = HOME / "start/start-3.npz"
    jobs = [
        ("turn", cmd, False, model, False, [u, v])
        for u in (0.25, 0.30, 0.35, 0.4, 0.45, 0.50, 0.6)
        for v in (0.15, 0.20, 0.25, 0.3, 0.35, 0.4)
    ]
    jobs.insert(0, ("turn", cmd, False, model, False, [1.0, 1.0]))
    with ThreadPoolExecutor(18) as pool:
        write(path, list(pool.map(trial, jobs)))


def verify(path, gains):
    jobs = [
        (name, cmd, True, HOME / f"start/start-{i}.npz", h, gain)
        for name, cmd in [("idle", np.zeros((3500, 2))), ("pad", stick())]
        for h in (False, True)
        for gain in gains
        for i in (3, 4, 5)
    ]
    with ThreadPoolExecutor(12) as pool:
        write(path, list(pool.map(trial, jobs)))


def drift(path):
    jobs = [
        ("still", np.zeros((4000, 2)), False, HOME / f"start/start-{i}.npz", False, [p, v])
        for i in (3, 4, 5)
        for p, v in [(0.25, 0.2), (0.25, 0.25), (0.30, 0.2), (0.30, 0.25), (0.35, 0.25), (0.35, 0.3)]
    ]
    with ThreadPoolExecutor(18) as pool:
        write(path, list(pool.map(trial, jobs)))


if __name__ == "__main__":
    if sys.argv[2:] == ["--drift"]:
        drift(Path(sys.argv[1]))
    elif len(sys.argv) == 2:
        sweep(Path(sys.argv[1]))
    else:
        verify(Path(sys.argv[1]), [list(map(float, v.split(","))) for v in sys.argv[2:]])
