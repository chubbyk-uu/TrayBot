"""E2 学生独立驾驶，整局评估与监督误差分开汇报。"""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

from bc_data import masks
from bc import chunks
from e0 import FIELDS, STAND, load_plan, new_run_target, problems
from student import CAPS, HIDDEN, HISTORY, SIZE, native, sample


def table(path, rows):
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), delimiter="\t", lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def weights(path):
    with np.load(path, allow_pickle=False) as p:
        return dict(weights=p["weights"], hz=int(p["hz"]), ema=bool(p["ema"]))


def road(row, ident):
    r = dict(row, id=ident, entry_mps=row["road"]["entry_mps"],
             positive_J=sum(row["cost"]["positive_J"]), issues="|".join(problems(row)))
    if r["pass"] != (not r["issues"]):
        raise ValueError(f"评分不符 {ident}")
    return {k: r[k] for k in FIELDS}


def closed(path, out, cases, jobs, trace, half=False):
    p = weights(path)
    stand = sample([dict(STAND["spec"], half=half)], stand=True, **p)[0][0]
    (out/"stand.json").write_text(json.dumps(stand, allow_nan=False)+"\n")
    scores, results = [], []
    for start in range(0, len(cases), jobs):
        part = cases[start:start+jobs]
        rows = sample([c["spec"] for c in part], jobs=jobs, **p)[0]
        for case, row in zip(part, rows, strict=True):
            scores.append(road(row, case["id"]))
            results.append(dict(id=case["id"], metrics=row))
    table(out/"scores.tsv", scores)
    table(out/"path.tsv", [dict(id=r["id"], **{k: r["metrics"]["road"][k] for k in
          ("entry_s", "clear_s", "entry_mps", "max_abs_y_m", "on_target", "covered", "off_map")})
          for r in results])
    with (out/"metrics.jsonl").open("x") as f:
        for r in results:
            print(json.dumps(r, allow_nan=False), file=f)
    if trace:
        saved = set()
        for c, entry, score in zip(cases, results, scores, strict=True):
            if score["pass"]:
                continue
            tag = (c["id"].split("/")[0], score["end"])
            if tag in saved:
                continue
            saved.add(tag)
            rows, states, log = sample([c["spec"]], trace=True, **p)
            r = rows[0]
            if r != entry["metrics"]:
                raise RuntimeError("失败回放不一致")
            at = min(len(log)-1, round(1000*r["first_violation_s"]))
            # Retain the onset of drift too, not only the last out-of-bounds frame.
            distance = np.linalg.norm(log[:, 17:19], axis=1)
            drift = np.flatnonzero((distance > .03) | (log[:, 19] > np.deg2rad(15)))
            first = int(drift[0]) if len(drift) else at
            np.savez_compressed(out/(c["id"].replace("/", "-")+".npz"),
                                log=log, decisions=states[0, :r["decisions"]], drift=first, violation=at)
    groups = dict(Counter(s["id"].split("/")[0] for s in scores if s["pass"]))
    print(out.name, "stand", stand["pass"], "passed", sum(groups.values()), groups,
          dict(Counter(s["end"] for s in scores)), flush=True)


def supervised(path, data, out):
    p = weights(path)
    pred, target, phase = [], [], []
    for row, x, f in chunks(data, p["hz"], "valid"):
        clean, recovery, _ = masks(f)
        use = clean | recovery
        obs = x[use].copy()
        if not p["ema"]:
            obs[:, HISTORY+6:] = 0
        if len(p["weights"]) > SIZE:
            full = len(p["weights"]) == SIZE+HIDDEN+1
            bounded = full and p["weights"][-1] == 2
            obs = np.column_stack((obs, native.student_heading(x, p["hz"], full, bool(bounded))[use]))
        pred.append(native.student_infer(p["weights"], obs)*CAPS)
        target.append(f["limited"][use])
        t = f["t"][use]*1e-6
        task = row["spec"]
        kind = task["kind"]
        labels = np.full(len(t), "other", dtype="<U10")
        if kind == "flat" and not task.get("challenge"):
            if task.get("yaw"):
                labels[(t >= 6) & (t < 9)] = "turn"
            else:
                labels[(t >= 7) & (t < 8)] = "cruise"
        if kind in ("step", "groove", "pit"):
            entry = row["metrics"]["road"]["entry_s"]
            if entry is not None:
                labels[(t >= entry) & (t < entry+1)] = "impact"
        labels[(t >= 1) & (t < 2)] = "idle"
        labels[t >= 15] = "stop"
        phase.append(labels)
    y = np.concatenate(target)
    err = np.concatenate(pred)-y
    phase = np.concatenate(phase)
    rows = []
    for label in ("all", "idle", "cruise", "turn", "impact", "stop", "other"):
        keep = np.ones(len(y), bool) if label == "all" else phase == label
        for j, axis in enumerate(("left", "right", "pitch", "roll")):
            for band in ("all", "small", "large"):
                valid = keep if band == "all" else keep & ((abs(y[:, j]) < .5) == (band == "small"))
                d = err[valid, j]
                rows.append(dict(phase=label, axis=axis, band=band, n=len(d),
                    mae=abs(d).mean() if len(d) else "NA", rms=np.sqrt(np.mean(d*d)) if len(d) else "NA",
                    p95=np.percentile(abs(d), 95) if len(d) else "NA", bias=d.mean() if len(d) else "NA",
                    rated_fraction=(abs(y[valid, j]) >= CAPS[j]-1e-7).mean() if len(d) else "NA"))
    table(out/"error.tsv", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--data", type=Path)
    parser.add_argument("--jobs", type=int, default=24)
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--half", action="store_true")
    parser.add_argument("models", nargs="+", type=Path)
    args = parser.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48:
        parser.error("需要 run/ 下的新目录和 1～48 个线程")
    cases = load_plan()
    if args.half:
        cases = [dict(c, spec=dict(c["spec"], half=True)) for c in cases]
    for model in args.models:
        dest = args.out/(model.parent.name+"-"+model.stem)
        dest.mkdir(parents=True)
        closed(model, dest, cases, args.jobs, args.trace, args.half)
        if args.data:
            supervised(model, args.data, dest)
