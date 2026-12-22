"""E1 按运动阶段统计实发力矩、角速度和球距。"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from e0 import load_plan, new_run_target, rollout


def rms(a):
    return np.sqrt(np.mean(np.square(a), axis=0))


def measure(trace, cols, start):
    """One second, 1 kHz motors and 500 Hz IMUs, all times in motor ticks."""
    w = trace[start:start+1000]
    if len(w) != 1000 or not np.array_equal(w[:, cols["t"]].ravel(), np.arange(start, start+1000)*1000):
        raise ValueError("窗口不完整")
    torque = w[:, cols["applied"]]
    power = torque*w[:, cols["rates"]]
    diff = (torque[:, 1]-torque[:, 0])*.5
    stats = dict(start_ms=start, ball_rms_mm=1000*rms(np.linalg.norm(w[:, cols["ball_truth"]], axis=1)),
                 positive_J=np.maximum(0, power).sum()/1000,
                 negative_J=np.minimum(0, power).sum()/1000)
    for key in ("body", "tray"):
        mask = w[:, cols[key]][:, 0] == w[:, cols["t"]].ravel()
        if mask.sum() != 500:
            raise ValueError("IMU 时间戳不匹配")
        stats[key+"_gyro_rms"] = rms(np.linalg.norm(w[mask, cols[key+"_gyro"]], axis=1))
    # Use the actual previous tick even at the start of the interval.
    u = np.column_stack([torque, diff])
    ac = u-u.mean(0)
    slew = (torque-w[:, cols["previous"]])*1000
    window = np.hanning(len(u))
    spectrum = np.fft.rfft(ac*window[:, None], axis=0)
    power = abs(spectrum)**2 * (2/(len(u)*np.dot(window, window)))
    power[-1] *= .5
    for k, name in enumerate(("left", "right", "pitch", "roll", "diff")):
        stats[name+"_rms"] = rms(u[:, k])
        stats[name+"_ac"] = rms(ac[:, k])
        stats[name+"_slew"] = rms(slew[:, k] if k < 4 else (slew[:, 1]-slew[:, 0])*.5)
        stats[name+"_hf"] = np.sqrt(power[30:201, k].sum())
        stats[name+"_peak_hz"] = 30+np.argmax(power[30:201, k])
    return stats, power


def student_trace(case, params):
    from student import sample
    rows, _, trace = sample([case["spec"]], trace=True, **params)
    rows[0]["id"] = case["id"]
    cols = dict(t=slice(0, 1), applied=slice(9, 13), previous=slice(13, 17),
                ball_truth=slice(17, 19), rates=slice(23, 27), body=slice(27, 28),
                body_gyro=slice(28, 31), tray=slice(31, 32), tray_gyro=slice(32, 35))
    return rows, [trace], cols


def baseline(out, jobs, model=None):
    if model:
        from bc_eval import weights
        params = weights(model)
        jobs = 1
    plan = [c for c in load_plan() if c["id"].startswith("local/") or
            c["id"].startswith("flat/") and c["spec"].get("maneuver", "straight") in ("straight", "brake")]
    table, spectra = [], []
    for i in range(0, len(plan), jobs):
        rows, logs, cols = student_trace(plan[i], params) if model else rollout(plan[i:i+jobs], jobs)
        for r, trace in zip(rows, logs, strict=True):
            if r["end"] != "time":
                raise RuntimeError(r["id"])
            windows = {"idle": 1000, "cruise": 7000, "stop": 15000} if r["id"].startswith("flat/") else {
                "impact": round(r["road"]["entry_s"]*1000)}
            for label, start in windows.items():
                metrics, power = measure(trace, cols, start)
                table.append(dict(id=r["id"], phase=label, stop_mae=r["stop_mae"], **metrics))
                spectra.append(power)
    with (out/"jitter.tsv").open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(table[0]), delimiter="\t", lineterminator="\n")
        writer.writeheader()
        writer.writerows(table)
    np.savez_compressed(out/"spectra.npz", power=np.array(spectra), hz=np.arange(501))
    for label in ("idle", "cruise", "impact", "stop"):
        subset = [r for r in table if r["phase"] == label]
        print(label, len(subset), json.dumps({k: round(float(np.mean([r[k] for r in subset])), 6)
              for k in ("ball_rms_mm", "diff_rms", "left_ac", "pitch_ac", "body_gyro_rms",
                        "tray_gyro_rms", "positive_J", "negative_J", "stop_mae")}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=12)
    parser.add_argument("--student", type=Path)
    args = parser.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48:
        parser.error("需要 run/ 下的新目录和 1～48 个线程")
    args.out.mkdir(parents=True)
    baseline(args.out, args.jobs, args.student)
