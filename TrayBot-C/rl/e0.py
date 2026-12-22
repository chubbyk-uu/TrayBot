"""V4 E0 教师力矩保持对照。全程使用原生 V2.1，输出仅用于诊断。"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from statistics import mean, median
import sys
import time
from types import SimpleNamespace

import numpy as np

from batch import ROOT, native

sys.path.insert(0, str(ROOT/"tools"))
from course import FIELDS, native as cli
from roads import problems
from run_paths import new_run_target

PLAN = ROOT/"reference/rl-e0/dev.jsonl"
DIGEST = "575025b0b66de48041581588d6091c01d9a55e990f882b7cbf4708344bfea199"
FREQUENCIES = (500, 250, 200, 100)
STAND = dict(id="stand/01", spec=dict(kind="flat", speed=1.2, seed=920099))


def load_plan():
    if hashlib.sha256(PLAN.read_bytes()).hexdigest() != DIGEST:
        raise ValueError("E0 清单与冻结版本不一致")
    return list(map(json.loads, PLAN.read_text().splitlines()))


def rollout(plan, jobs, hz=0, limited=False, phase=0, record=True, stand=False):
    specs = json.dumps([c["spec"] for c in plan], allow_nan=False)
    raw, data, schema = native.hold(str(ROOT), specs, jobs, hz, limited, phase, record, stand)
    rows = json.loads(raw)
    for case, r in zip(plan, rows, strict=True):
        r["id"] = case["id"]
        if not r["valid"] or r["end"] == "numeric":
            raise RuntimeError(f"无效仿真 {case['id']}")
        if not stand:
            r["entry_mps"] = r["road"]["entry_mps"]
            r["positive_J"] = sum(r["cost"]["positive_J"])
            r["issues"] = "|".join(problems(r))
            if r["pass"] != (not r["issues"]):
                raise ValueError(f"评分不一致 {case['id']}")
    return rows, data, {k: slice(*v) for k, v in json.loads(schema).items()}


def verify(plan, jobs, out):
    folder = out/"cli"
    folder.mkdir()
    args = SimpleNamespace(controller="mpc21", jobs=jobs, case=None, tmp=None,
                           exe=ROOT/"build/traybot", out=folder)
    prefixed = [dict(c, id="dev/"+c["id"]) for c in plan]
    baseline = list(cli(prefixed, args))
    (folder/"scores.json").write_text(json.dumps(baseline, allow_nan=False))
    return check(plan, jobs, out, baseline)


def check(plan, jobs, out, baseline):
    digest = hashlib.sha256()
    ticks = 0
    for i in range(0, len(plan), jobs):
        part = plan[i:i+jobs]
        ref, a, fields = rollout(part, jobs)
        test, b, _ = rollout(part, jobs, 500)
        for j, (x, y) in enumerate(zip(ref, test, strict=True)):
            raw = baseline[i+j]
            if raw["id"] != "dev/"+x["id"]:
                raise RuntimeError("原生清单错位")
            for key in FIELDS[1:]:
                if x[key] != raw[key]:
                    raise RuntimeError((x["id"], key, raw[key], x[key]))
            if x != y or not np.array_equal(a[j].view('u8'), b[j].view('u8')):
                different = np.flatnonzero((a[j].view('u8') != b[j].view('u8')).any(1))
                k = int(different[0]) if different.size else x["ticks"]-1
                window = slice(max(0, k-200), k+201)
                np.savez_compressed(out/"mismatch.npz", native=a[j, window], held=b[j, window])
                raise RuntimeError(("500 Hz 不等价", x["id"], k))
            ticks += x["ticks"]
        digest.update(a.data)
    report = dict(cases=len(plan), ticks=ticks, sha256=digest.hexdigest(), manifest=DIGEST,
                  columns={k:[s.start,s.stop] for k,s in fields.items()})
    (out/"identity.json").write_text(json.dumps(report, indent=2)+"\n")
    print("500 Hz exact", len(plan), ticks, digest.hexdigest(), flush=True)


def benchmark(plan, jobs, out):
    # No trace copying, FFT or disk I/O inside the timing window.
    rollout(plan[:jobs], jobs, 250, True, record=False)
    runs = []
    prev = {}
    with (out/"times.jsonl").open("x") as log:
        for order in (FREQUENCIES, FREQUENCIES[::-1], (200, 500, 100, 250)):
            for hz in order:
                start = time.monotonic()
                rows, _, _ = rollout(plan, jobs, hz, True, record=False)
                elapsed = time.monotonic()-start
                if prev.setdefault(hz, rows) != rows:
                    raise RuntimeError(f"{hz} Hz 重复结果不一致")
                sim = sum(m["duration_s"] for m in rows)
                n = sum(m["decisions"] for m in rows)
                runs.append(dict(hz=hz, jobs=jobs, seconds=elapsed, sim_s=sim, decisions=n,
                                 early=sum(m["end"] != "time" for m in rows), realtime=sim/elapsed,
                                 steps_s=n/elapsed, seconds_per_case=elapsed/len(rows)))
                print(json.dumps(runs[-1]), file=log, flush=True)
    for hz in FREQUENCIES:
        print(hz, "Hz", round(median(r["realtime"] for r in runs if r["hz"] == hz), 2), "x", flush=True)


def diagnostics(trace, cols):
    def field(k):
        return trace[:, cols[k]]

    def rms(x):
        return float(np.sqrt(np.mean(x*x)))

    t = field("t")[:, 0]
    pick = field("decision")[:, 0] > 0
    if not np.isfinite(trace).all() or not np.array_equal(t, np.arange(len(t))*1000):
        raise RuntimeError("非有限状态或时钟错误")
    stamp = field("scan")
    valid = pick & (stamp[:, 2] > 0)
    for key in ("body", "tray", "wheels", "gimbal", "ball", "scan"):
        sample, arrival, used = field(key).T
        if ((used > 0) & ((sample > arrival) | (arrival > t))).any():
            raise RuntimeError(f"{key} 时间戳错误")
    data = dict(imu_age_ms=mean(t[pick]-field("body")[pick, 0])/1000,
                teacher_age_ms=mean(t[pick]-field("source")[pick, 0])/1000,
                scan_age_ms=mean(t[valid]-stamp[valid, 0])/1000 if valid.any() else None,
                clipped_ticks=int((np.abs(field("request")-field("limited")) > 1e-8).any(1).sum()))
    torque = field("applied")
    # Encoder samples (500 Hz), one-second non-overlapping Hann windows.
    rate = field("joint_rate")[::2]
    n = len(rate)//500
    if n:
        windows = rate[:n*500].reshape(n, 500, 2)
        w = np.hanning(500)
        spectrum = np.fft.rfft((windows-windows.mean(1, keepdims=True))*w[None, :, None], axis=1)
        power = (2/(500*np.dot(w,w))) * np.square(abs(spectrum[:, 30:201])).mean(2)
        band = np.sqrt(power.sum(1))
        data.update(hf_median=float(np.median(band)), hf_peak_hz=int(power.mean(0).argmax())+30,
                    hf_three_s=max((min(band[i:i+3]) for i in range(n-2)), default=None))
    data.update(joint_rms=rms(rate), tray_gyro_rms=rms(field("tray_gyro")[::2,:2]),
                wheel_slew=rms(np.diff(torque[:,:2], axis=0)*1000),
                tray_slew=rms(np.diff(torque[:,2:], axis=0)*1000))
    return data


def assess(plan, jobs, out, variants):
    reports = {}
    for key, hz, limited, phase in variants:
        results = []
        with (out/f"{key}.jsonl").open("x") as f:
            for start in range(0, len(plan), jobs):
                part = plan[start:start+jobs]
                rows, traces, fields = rollout(part, jobs, hz, limited, phase)
                for r, trace in zip(rows, traces, strict=True):
                    x = trace[:r["ticks"]]
                    r["diag"] = diagnostics(x, fields)
                    r["trace_sha"] = hashlib.sha256(x.data).hexdigest()
                    if not r["pass"]:
                        center = round(1000*r["first_violation_s"])
                        np.savez_compressed(out/f"{key}-{r['id'].replace('/', '-')}.npz",
                                            trace=x[max(0, center-350):center+251])
                    print(json.dumps(r, allow_nan=False), file=f)
                    results.append(r)
                del traces, trace, x
        reports[key] = results
        print(key, sum(r["pass"] for r in results), "passed",
              sum(r["end"] != "time" for r in results), "early", flush=True)
    return reports


def variants():
    yield "native", 0, False, 0
    for hz in FREQUENCIES:
        for limited in (False, True):
            yield ("clip" if limited else "raw")+str(hz), hz, limited, 0


def standing(jobs, out):
    with (out/"stand.jsonl").open("x") as f:
        for key, hz, limited, phase in variants():
            rows, data, cols = rollout([STAND], jobs, hz, limited, phase, stand=True)
            r = rows[0]
            r.update(variant=key, diag=diagnostics(data[0,:r["ticks"]], cols))
            print(json.dumps(r, allow_nan=False), file=f)


def phases():
    for hz in (250, 200):
        for offset in range(1, 1000//hz):
            yield f"clip{hz}+{offset}", hz, True, offset*1000


def write_table(folder, reports):
    base = reports["native"]
    with (folder/"cases.tsv").open("x", newline="") as f:
        keys = list(dict.fromkeys(k for rows in reports.values() for r in rows for k in r["diag"]))
        writer = csv.DictWriter(f, fieldnames=["variant", *FIELDS, *keys, "trace_sha"],
                                delimiter="\t", extrasaction="ignore", lineterminator="\n")
        writer.writeheader()
        for name, rows in reports.items():
            for a, b in zip(base, rows, strict=True):
                if a["id"] != b["id"]:
                    raise ValueError("非配对工况")
                writer.writerow(dict(b, variant=name, **b["diag"]))
    summary = {}
    for key, rows in reports.items():
        pairs = list(zip(base, rows, strict=True))
        summary[key] = dict(passed=sum(r["pass"] for r in rows),
                            gained=[b["id"] for a,b in pairs if not a["pass"] and b["pass"]],
                            lost=[b["id"] for a,b in pairs if a["pass"] and not b["pass"]],
                            early=[r["id"] for r in rows if r["end"] != "time"])
        for group in ("flat","mixed","local","disturb"):
            part = [(a,b) for a,b in pairs if a["id"].startswith(group+"/")]
            done = [(a,b) for a,b in part if a["end"] == b["end"] == "time"]
            good = [(a,b) for a,b in part if a["pass"] and b["pass"]]
            stats = dict(passed=sum(b["pass"] for _,b in part))
            for label, matches in (("completed",done),("passed_both",good)):
                values = {"n":len(matches)}
                if matches:
                    for field in ("ball_rms_mm","ball_peak_mm","speed_mae","yaw_mae","stop_mae","entry_mps"):
                        if all(r[field] is not None for pair in matches for r in pair):
                            values[field] = [mean(r[field] for r in group_rows) for group_rows in zip(*matches)]
                stats[label] = values
            summary[key][group] = stats
    (folder/"summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")


def half_step(plan, jobs, out):
    sub = out/"half"
    sub.mkdir()
    finer = [dict(c, spec=dict(c["spec"], half=True)) for c in plan]
    reports = assess(finer, jobs, sub, (v for v in variants() if not v[1] or v[2]))
    write_table(sub, reports)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=24)
    ap.add_argument("--phases", action="store_true", help="扫描 200 和 250 Hz 的其余启动相位")
    ap.add_argument("--half", action="store_true", help="额外复测 0.5 ms 积分")
    args = ap.parse_args()
    out = args.out
    if not new_run_target(out) or not 1 <= args.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    plan = load_plan()
    out.mkdir(parents=True)
    (out/"dev.jsonl").write_bytes(PLAN.read_bytes())
    verify(plan, args.jobs, out)
    benchmark(plan, args.jobs, out)
    reports = assess(plan, args.jobs, out, variants())
    standing(args.jobs, out)
    if args.phases:
        reports.update(assess(plan, args.jobs, out, phases()))
    write_table(out, reports)
    if args.half:
        half_step(plan, args.jobs, out)


if __name__ == "__main__":
    main()
