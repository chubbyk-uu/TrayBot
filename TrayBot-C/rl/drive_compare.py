"""同一段真实摇杆输入横评冻结模型。原版命令行的逐场数据用作入口交叉检查。"""

import sys, json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from e6 import native, ROOT, REF, weights, read, write, check, digest

FOLDER = REF / "drive-dagger"


def compare(out):
    out.mkdir()
    raw = np.loadtxt(FOLDER / "inputs.csv", skiprows=1, delimiter=",")
    check((raw[:, 2] == 0).all() and np.all(np.diff(raw[:, 0]) >= 0), "时序错误")
    idx = np.searchsorted(raw[:, 0], np.arange(6000) * 10000, side="right") - 1
    stick = np.zeros((6000, 2))
    stick[idx >= 0] = raw[idx[idx >= 0], 3:5]
    arms = {
        k: (k if k in ("mpc21", "gate") else "student", weights(k))
        for k in ("mpc21", "gate", "bc", "seed1", "dagger", "seed3", "ppo")
    }
    for line in (REF / "rl-v5/SHA256SUMS").read_text().splitlines():
        sha, f = line.split()
        if f.endswith("-64.npy"):
            p = REF / "rl-v5" / f
            check(digest(p) == sha, f)
            arms[f[:-7]] = (f.split("-")[1], np.load(p))
    check(len(arms) == 13, "模型不全")
    controls = {r["case"]: r for r in read(FOLDER / "results.tsv")}

    def run(job):
        name, half, label = job
        arm, w = arms[label]
        cmd = stick.copy()
        if name == "forward":
            cmd[:, 1] = 0
        if name == "yaw":
            cmd[:, 0] = 0
        raw, data = native.drive_replay(str(ROOT), arm, w, cmd, name == "arena", half)
        m = json.loads(raw)
        n = int(np.ceil(m["duration_s"] * 1000 - 1.0e-7))
        x = data[:n]
        check(m["valid"] and m["end"] != "numeric" and np.isfinite(x).all(), job)
        if label in ("mpc21", "dagger"):
            cli = controls[f"{name}-{label}-" + ("0.5" if half else "1")]
            check(
                m["end"] == cli["end"]
                and m["ball_peak_mm"] == float(cli["peak_mm"])
                and m["ball_rms_mm"] == float(cli["rms_mm"]),
                (job, m["ball_peak_mm"], cli),
            )
        if name == "arena" and not half:
            np.savez_compressed(out / (label + ".npz"), pose=x[:, 0:2], ball=x[:, 2:4])

        def span(k):
            return np.rad2deg(np.ptp(x[32000:39000, k])) if n >= 39000 else None

        return dict(
            case=name,
            half=half,
            model=label,
            end=m["end"],
            seconds=m["duration_s"],
            pitch_pp=span(0),
            roll_pp=span(1),
            rms_mm=m["ball_rms_mm"],
            peak_mm=m["ball_peak_mm"],
        )

    jobs = [
        (name, half, label)
        for name, half in [
            ("arena", False),
            ("arena", True),
            ("flat", False),
            ("forward", False),
            ("yaw", False),
        ]
        for label in arms
    ]
    with ThreadPoolExecutor(10) as exe:
        rows = list(exe.map(run, jobs))
    write(out / "policies.tsv", rows)
    for label in arms:
        print(label, *[f"{r['end']} {r['peak_mm']:.2f}" for r in rows if r["model"] == label])


if __name__ == "__main__":
    compare(Path(sys.argv[1]))
