"""V5-3。冻结六个末批模型，每个与两个原版控制器跑相同开发工况。"""

import json, sys, os
from pathlib import Path
import numpy as np
from e6 import batch, write, check
from v5 import rollout, batches
from v5_train import SEEDS, BUDGET
from v5_probe import rms
from vibration import band_rms


def models(folder):
    arms = dict(mpc21=None, gate=None)
    for seed in SEEDS:
        for mode in ("active", "gated"):
            label = f"{seed}-{mode}"
            arms[label] = np.load(folder / f"{label}-{BUDGET}.npy")
    return arms


def simulate(group, label, w, bench=False, stand=False):
    if w is None:
        rows, x, t = batch(group, label, 1 if bench else 24, 8 if stand else 1, bench)
        return rows, x, t
    b = rollout(
        group,
        label.split("-")[1],
        weights=w,
        record=True,
        jobs=1 if bench else 24,
        stand=stand,
        seconds=128 if stand else 16,
    )
    # Match E6 slots for update, control, solve and neural inference.
    # Slot 2 (including physics) is unused in this comparison.
    t = b.trace[:, :, [85, 87, 86, 86, 84]] if bench else None
    if bench:
        t[:, :, 2] = np.nan
    return b.rows, b.trace, t


def score(plan, arms, out):
    out.mkdir()
    results = []
    for half in (False, True):
        dt = 2 if half else 1
        for cases in batches(plan, 16):
            group = [dict(c, spec=dict(c["spec"], half=half)) for c in cases]
            ref = {}
            for arm, w in arms.items():
                rows, trace, _ = simulate(group, arm, w)
                for i, r in enumerate(rows):
                    n = r["counts"]["physics"]
                    x = trace[i, :n:dt]
                    road = r["road"]
                    if arm == "mpc21":
                        ref[i] = (r, x.copy())
                    orig, b = ref[i]
                    l = min(len(b), len(x))
                    delta = x[:l, 5:9] - b[:l, 5:9]
                    check(np.array_equal(x[:l, 15:17], b[:l, 15:17]), "指令变更")
                    t = round(1000 * (5.0 if r["id"].startswith("push/") else orig["road"]["entry_s"] or 5.0))
                    t = max(0, t)
                    p = x[t : t + 200]
                    z = x[t + 200 : t + 1000]
                    v = cases[i]["spec"]["speed"]
                    record = dict(
                        arm=arm,
                        id=r["id"],
                        half=half,
                        passed=r["pass"],
                        end=r["end"],
                        duration=r["duration_s"],
                        cause=r.get("first_violation", ""),
                        gain=int(r["pass"]) - int(orig["pass"]),
                        new_end=orig["end"] == "time" and r["end"] != "time",
                        ball=r["ball_rms_mm"],
                        peak=r["ball_peak_mm"],
                        speed=r["speed_mae"],
                        yaw=r["yaw_mae"],
                        stop=r["stop_mae"],
                        tilt=r["max_tilt_deg"],
                        entry=road["entry_mps"],
                        on_target=road["on_target"],
                        covered=road["covered"],
                        first200=p[:, 0].max() if len(p) == 200 else None,
                        last800=abs(z[:, 1] - v).mean() if len(z) == 800 else None,
                        sat=x[:, 4].mean(),
                        fallback=r["mpc"]["fallback"],
                        timeout=r["mpc"]["status"]["timeout"],
                        solves=sum(r["mpc"]["status"].values()),
                        stand_delta=rms(delta[500:1500]),
                        impact_delta=rms(delta[t : t + 500]) if l >= t + 500 else None,
                        idle_hf=rms(band_rms(x[500:1500, 5:9], 1000)),
                        stop_hf=rms(band_rms(x[15000:, 5:9], 1000)) if len(x) == 16000 else None,
                        pref=rms(x[:, 22:25] / [0.5, 0.03, 0.03]) if w is not None else None,
                    )
                    results.append(record)
                    if (r["end"] != "time" or record["gain"]) and w is not None:
                        center = min(
                            len(x) - 1, round((r.get("first_violation_s") or r["duration_s"]) * 1000)
                        )
                        np.savez_compressed(
                            out / f"{arm}-{dt}-{r['id'].split('/')[-1]}.npz",
                            start=max(center - 500, 0),
                            segment=x[max(0, center - 500) : center + 250, :39],
                        )
                del trace
    write(out / "scores.tsv", results)
    for arm in arms:
        print(
            arm,
            *[
                (
                    sum(r["passed"] for r in results if r["arm"] == arm and r["half"] == h),
                    sum(r["new_end"] for r in results if r["arm"] == arm and r["half"] == h),
                )
                for h in (False, True)
            ],
        )


def parking(arms, out):
    out.mkdir()
    case = dict(id="long/stand/01", spec=dict(kind="flat", test="stand", speed=1.2, seed=0))
    results = []
    for label, w in arms.items():
        rows, data, _ = simulate([case], label, w, stand=True)
        r = rows[0]
        x = data[0, : r["counts"]["physics"]]
        check(not x[:, 15:17].any(), "驻车指令")
        v = x[32000:, 1] * 1000
        intervals = x[15999::16000, 11] * 1000
        hf = [rms(band_rms(x[t : t + 1000, 5:9], 1000)) for t in range(1000, len(x) - 999, 1000)]
        results.append(
            dict(
                arm=label,
                end=r["end"],
                duration=r["duration_s"],
                net_mm=x[-1, 11] * 1000,
                max_mm=abs(x[:, 11]).max() * 1000,
                mean_mm_s=v.mean() if len(v) else None,
                abs_mm_s=abs(v).mean() if len(v) else None,
                ball=r["ball_rms_mm"],
                peak=r["ball_peak_mm"],
                hf=np.mean(hf),
                hf_max=max(hf),
                **{f"x{i * 16}": p for i, p in enumerate(intervals, 1)},
            )
        )
    write(out / "parking.tsv", results)


def latency(arms, out):
    out.mkdir()
    cpu = min(os.sched_getaffinity(0))
    os.sched_setaffinity(0, {cpu})
    plan = [
        dict(id=f"latency/{i}", spec=dict(seed=0, speed=1.2, **s))
        for i, s in enumerate(
            [
                dict(kind="flat", yaw=0.6),
                dict(kind="route", grade=8, mm=10, length=6),
                dict(kind="step", side="left", mm=10),
            ]
        )
    ]
    result = []
    for label, w in arms.items():
        rows, _, t = simulate(plan, label, w, bench=True)
        check(all(r["end"] == "time" for r in rows), label)
        for phase in ("decision", "hold"):
            a = t[:, 1000:, :][:, (np.arange(15000) % 10 == 0) == (phase == "decision"), :].reshape(-1, 5)
            r = dict(arm=label, phase=phase, n=len(a), cpu=cpu)
            for name, j in [("update", 0), ("control", 1), ("solve", 3), ("infer", 4)]:
                r[name + "50"], r[name + "99"] = np.percentile(a[:, j], [50, 99])
            result.append(r)
    write(out / "latency.tsv", result)


if __name__ == "__main__":
    folder, output, source = map(Path, sys.argv[1:])
    arms = models(folder)
    plan = [json.loads(line) for line in source.read_text().splitlines()]
    check(len(plan) == 96, "清单不完整")
    output.mkdir()
    score(plan, arms, output / "dev")
    parking(arms, output / "stand")
    latency(arms, output / "bench")
