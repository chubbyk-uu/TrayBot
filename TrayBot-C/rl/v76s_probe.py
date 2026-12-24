import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from v76r_park import variants
from v761_eval import make_plan, simulate, write
from v761b_eval import roads

w = variants(Path("reference/rl-v76/r-flat/ema.npy"))[-1]
tests = [
    (n, s)
    for n, s, c in make_plan()
    if s.get("profile")
    and (
        (n.startswith("brake/") and s["speed"] in (1.6, 3.0))
        or (
            n.startswith("M3/")
            and s["speed"] == 3
            and s["height"] in (630, 830, 1030)
            and s["mode"] == "fixed_mass"
        )
    )
]


def one(job):
    key, a, n, s = job
    m, x = simulate(a, s)
    return {
        "arm": key,
        "name": n,
        "kind": s["kind"],
        "profile": s.get("profile", "level"),
        "end": m["end"],
        "passed": m["pass"],
        "t": m["duration_s"],
        "speed": m["speed_mae"],
        "yaw": m["yaw_mae"],
        "stop": m["stop_mae"],
        "tilt": m["max_tilt_deg"],
        "peak": abs(x[:, 6]).max(),
        "launch": abs(x[1999:4499, 6] - x[1999:4499, 8]).mean(),
    }


if __name__ == "__main__":
    d = Path(sys.argv[1])
    jobs = [("R", w, n, s) for n, s in roads()]
    for key, channels in [
        ("angle", [6]),
        ("rate", [8]),
        ("gimbal", [6, 8]),
        ("tray", [15]),
        ("both", [6, 8, 15]),
        ("prev", [17]),
    ]:
        for gain in [0, 0.5, 0.8, 1.0, 1.2]:
            if gain == 1 and key != "angle":
                continue
            a = w.copy()
            for f in channels:
                a[: 256 * 134].reshape(256, 134)[:, f:114:19] *= gain
            jobs.extend([(key + str(gain), a, n, s) for n, s in tests])
    with ThreadPoolExecutor(14) as pool:
        rows = list(pool.map(one, jobs))
    write(d / "probe.tsv", rows)
