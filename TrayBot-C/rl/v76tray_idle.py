"""同一 128 秒零指令下按时间段看云台、车身和球的振幅。只读检查点。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from manual import bands
from v76pure_eval import save
from v76tray import frozen_chassis
from v76tray_eval import cases, simulate


def peak_hz(series):
    if series.std() < 1e-6:
        return None
    amplitude = abs(np.fft.rfft((series - series.mean()) * np.hanning(len(series))))
    f = np.fft.rfftfreq(len(series), .02)
    use = (f > .1) & (f <= 12.)
    return f[use][amplitude[use].argmax()]


def analyze(job):
    w, source, label, half, case = job
    m, x = simulate(w, np.load(source), half, case)
    rows = []
    for start, end in ((0, 8), (8, 32), (32, 64), (64, 104), (104, 128)):
        if len(x) < end*1000:
            break
        t = x[start*1000:end*1000]
        low = t[19::20]
        angles = np.rad2deg(low[:, :2])
        desired = np.rad2deg(low[:, 22:24])
        pitch = np.rad2deg(low[:, 13])
        ball = 1000*low[:, 2:4]
        # World targets and joint angles are in different frames.
        r = dict(arm=label, half=half, end=m["end"], start=start, until=end, seconds=m["duration_s"],
                 net_mm=1000*np.linalg.norm(low[-1, 10:12]),
                 ball_mm=np.sqrt(np.mean(np.sum(ball**2, axis=1))),
                 body_pitch_deg=pitch.std(), hf_nm=bands(t[:, 14:18])[3],
                 parked=low[:, 25].mean())
        for k, axis in enumerate(("pitch", "roll")):
            r[axis] = angles[:, k].std()
            r[axis+"_hz"] = peak_hz(angles[:, k])
            r[axis+"_target"] = desired[:, k].std()
            r[axis+"_target_hz"] = peak_hz(desired[:, k])
            r[axis+"_ball_mm"] = ball[:, k].std()
            r[axis+"_ball_hz"] = peak_hz(ball[:, k])
        rows.append(r)
    return rows


def run(root, out, batches):
    drive = frozen_chassis()
    case = next(c for c in cases() if c[0] == "park/830-fixed_mass")
    jobs = [(drive, root/f"batch-{b:04d}"/"ema.npy", b, False, case) for b in batches]
    if 3200 in batches:
        for tag in ("ema", "raw"):
            for half in (False, True):
                if half or tag == "raw":
                    jobs.append((drive, root/"batch-3200"/(tag+".npy"), tag, half, case))
    with ThreadPoolExecutor(6) as pool:
        rows = [r for group in pool.map(analyze, jobs) for r in group]
    save(out, rows)
    print(len(rows), "intervals")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--batches", type=int, nargs="+", default=[250, 500, 1000, 1500, 2000, 2500, 3000, 3200])
    a = cli.parse_args()
    run(a.root, a.out, a.batches)
