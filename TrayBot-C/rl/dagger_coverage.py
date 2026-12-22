"""复采 E2.5-C 的训练池，只统计可靠标签，不保存逐拍训练数组。"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from bc_data import capture, fields, masks, plan
from bc_eval import table, weights
from dagger import BLOCKS, SEEDS, baseline, scenarios
from e0 import ROOT, load_plan, new_run_target
from handover import GROOVES
from shadow import collect, digest
from student import CHANNELS, HISTORY, INPUTS, native

ARCHIVE = ROOT/"reference/rl-e25c"


def steering(case, seed, data, f, good, x, *, groove=False):
    # Near rest is defined by the student's measured motion, independent of the label.
    t, speed, yaw = data[:, :3].T
    diff = .5*(f["limited"][:, 1]-f["limited"][:, 0])
    use = (good & (t >= 6.5e6) & (t < 9e6) if groove else
           good & (t >= 15e6) & (t < 16e6) & (abs(speed) < .05) & (abs(yaw) < .01))
    large = use & (abs(diff) > .1)
    spec = case["spec"]
    kind = spec.get("maneuver", spec["kind"])
    integral = f["yaw_integral"]
    # Compare directions only, using the student's pre-action inputs including masked ticks.
    error = -x[:, HISTORY-CHANNELS+6].astype(float)*.6
    ema = -x[:, HISTORY+6+7+2]
    leaky = -native.student_heading(np.ascontiguousarray(x[:, :INPUTS]), 200)
    history = np.r_[0., np.cumsum(error[:-1])]*.005
    return dict(seed=seed, id=case["id"], kind=kind, selected=use.sum(), large=large.sum(),
                raw_turn=(large & (abs(f["yaw"][:, 1]) > .01)).sum(),
                demand_turn=(large & (abs(f["yaw"][:, 2]) > .01)).sum(),
                course=(large & (f["course_blend"] > .01)).sum(),
                recovery=(large & f["recovery"].any(1)).sum(),
                integral=(large & (abs(integral) > .1)).sum(),
                aligned=(large & (diff*integral > 0)).sum(),
                ema_aligned=(large & (diff*ema > 0)).sum(),
                leaky_aligned=(large & (diff*leaky > 0)).sum(),
                history_aligned=(large & (diff*history > 0)).sum(),
                history_large=(use & (abs(history) > .1)).sum(),
                history_overlap=(large & (abs(history) > .1)).sum(),
                saturated=(large & (abs(integral) >= .35)).sum())


def observations(x, f):
    frame = x[:, HISTORY-CHANNELS:HISTORY]
    return np.column_stack((f["t"], frame[:, 3]*3, frame[:, 4]*2, f["previous"], f["limited"]))


def development(out, jobs):
    """Check the same sign hypotheses on first-round students outside the training pool."""
    cases = load_plan()
    with (ARCHIVE/"scores.tsv").open() as stream:
        scores = {(r["mode"], int(r["seed"]), r["id"]): r
                  for r in csv.DictReader(stream, delimiter="\t") if r["half"] == "False"}
    rows = []
    for mode in ("equal", "taper"):
        for seed in SEEDS:
            w = weights(ARCHIVE/f"{mode}-{seed}.npz")["weights"]
            for start in range(0, len(cases), jobs):
                group = cases[start:start+jobs]
                b = collect(group, w, jobs, record=False)
                for i, case in enumerate(group):
                    r = b.rows[i]
                    ref = scores[mode, seed, case["id"]]
                    if r["end"] != ref["end"] or r["ball_rms_mm"] != float(ref["ball_rms_mm"]):
                        raise ValueError("开发集未复现")
                    f = b.label(i)
                    x = b.states[i, :r["decisions"]]
                    clean, recovery, _ = masks(f)
                    for groove in ([False, True] if case["id"] in GROOVES else [False]):
                        stats = steering(case, seed, observations(x, f), f, clean | recovery, x, groove=groove)
                        rows.append(dict(mode=mode, phase="groove" if groove else "stop", **stats))
    table(out/"dev.tsv", rows)
    print("dev", len(rows))


def pool(seed, jobs, turns):
    # Recreate the original teacher rollouts or the same student's on-policy samples.
    cases = scenarios() if seed else plan("train", BLOCKS)
    if seed:
        with (ARCHIVE/"samples.tsv").open() as stream:
            ref = {r["id"]: r for r in csv.DictReader(stream, delimiter="\t") if int(r["seed"]) == seed}
        w = weights(baseline(seed))["weights"]
    else:
        ref = {r["id"]: r for r in map(json.loads, (ROOT/"reference/rl-e2/teacher.jsonl").read_text().splitlines())
               if r["hz"] == 200}
    for start in range(0, len(cases), jobs):
        group = cases[start:start+jobs]
        if seed:
            b = collect(group, w, jobs, record=False)
            rows, xs, ys, schema = b.rows, b.states, b.labels, b.schema
        else:
            rows, xs, ys, schema = capture(group, jobs, 200)
        for i, case in enumerate(group):
            r = rows[i]
            n = r["decisions"]
            x, y = xs[i, :n], ys[i, :n]
            old = ref[case["id"]]
            if seed:
                if digest(x) != old["states"] or digest(y) != old["labels"]:
                    raise ValueError("纠错样本与归档不符")
            elif any(r[k] != old[k] for k in ("end", "ball_rms_mm", "yaw_mae", "stop_mae")):
                raise ValueError("教师示范与归档不符")
            f = fields(y, schema)
            clean, recovery, _ = masks(f)
            good = clean | recovery
            t = f["t"]
            windows = ((t >= 1e6) & (t < 2e6)) | ((t >= 15e6) & (t < 16e6))
            data = observations(x, f)
            if seed:
                turns.append(steering(case, seed, data, f, good, x))
            yield int(good.sum()), data[good & windows]


def count(samples, size, seed, source):
    ms, speed, yaw = samples[:, :3].T
    previous, label = samples[:, 3:7], samples[:, 7:11]
    diff = (label[:, 1]-label[:, 0])*.5
    for name, lo, hi in (("idle", 1, 2), ("stop", 15, 16)):
        use = (ms >= lo*1e6) & (ms < hi*1e6)
        slow = use & (abs(speed) < .05) & (abs(yaw) < .1)
        small = slow & (abs(label[:, :2]).max(1) < .05)
        still = slow & (abs(yaw) < .01)
        last_diff = (previous[use, 1]-previous[use, 0])*.5
        yield dict(source=source, seed=seed, phase=name, pool=size, reliable=use.sum(), slow=slow.sum(),
                   small=small.sum(), share=use.sum()/size, small_share=small.sum()/size,
                   still=still.sum(), still_turn=(still & (abs(diff) > .1)).sum(),
                   yaw_p95=np.percentile(abs(yaw[use]), 95),
                   prev_wheel_p95=np.percentile(abs(previous[use, :2]), 95),
                   prev_diff_p99=np.percentile(abs(last_diff), 99),
                   prev_pitch_p99=np.percentile(abs(previous[use, 2]), 99),
                   teacher_diff_p95=np.percentile(abs(diff[use]), 95),
                   teacher_pitch_p95=np.percentile(abs(label[use, 2]), 95))


def main(out, jobs):
    rows, turns = [], []
    with (ARCHIVE/"training.tsv").open() as stream:
        counts = {int(r["seed"]): int(r["extra_samples"]) for r in csv.DictReader(stream, delimiter="\t")
                  if r["mode"] == "equal"}
    counts[0] = 611768
    for seed in (0, *SEEDS):
        sizes, arrays = zip(*pool(seed, jobs, turns))
        data = np.concatenate(arrays)
        if counts[seed] != sum(sizes):
            raise ValueError("训练池大小与第一轮不符")
        rows.extend(count(data, counts[seed], seed, "correction" if seed else "expert"))
        if not seed:
            original = data
        else:
            rows.extend(count(np.concatenate((original, data)), counts[0]+counts[seed], seed, "merged"))
    table(out/"coverage.tsv", rows)
    table(out/"steering.tsv", turns)
    print("labels", sum(counts.values()))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--jobs", default=24, type=int)
    ap.add_argument("--dev", action="store_true", help="只在 E2.5-C 开发轨迹上复核方向")
    args = ap.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    args.out.mkdir(parents=True)
    if args.dev:
        development(args.out, args.jobs)
    else:
        main(args.out, args.jobs)
