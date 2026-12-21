"""冻结 B-0250，在开发组匹配轮矩强度，在新样本上复核四组表现。"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from batch_c import PolicyC, ROOT, Sample, scenarios
from evaluate import compare

ACTOR = ROOT/"reference/rl-v3c2/B-0250.npz"
SPLITS = {"dev": (83101, 48), "test": (93101, 120)}


def evaluate(cases, policy, jobs, **options):
    rows = []
    energy = duration = 0.
    for i in range(0, len(cases), jobs):
        b = Sample(cases[i:i + jobs], policy, jobs=jobs, **options)
        b.validate()
        for index in range(len(b.metrics)):
            total = b.wheel_correction(index)["all"]
            energy += total["nm2_s"]
            duration += total["seconds"]
        rows.extend(b.metrics)
    return rows, math.sqrt(energy/duration)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=24)
    parser.add_argument("--split", choices=SPLITS, required=True)
    parser.add_argument("--scale", type=float, help="从开发组确定的固定系数，仅供 test 使用")
    args = parser.parse_args()
    folder = args.out.resolve()
    if ROOT/"run" not in folder.parents or folder.exists() or args.out.is_symlink():
        parser.error("需要 run/ 下的新目录")
    if not 1 <= args.jobs <= 128:
        parser.error("需要 1～128 个工作线程")
    if ((args.split == "test") != (args.scale is not None)
            or (args.scale is not None and not 0 <= args.scale <= 1)):
        parser.error("仅 test 需要指定开发组确定的 --scale，范围为 0～1")
    seed, count = SPLITS[args.split]
    cases = scenarios(args.split, seed, count, difficulty=.4)
    folder.mkdir(parents=True)
    plan = json.dumps(cases, sort_keys=True, allow_nan=False)
    (folder/"plan.json").write_text(plan)
    policy = PolicyC.load(ACTOR)
    scale = args.scale
    runs, rms = {}, {}
    fields = ("pass", "end", "ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae")
    with (folder/"cases.tsv").open("x", newline="") as out:
        writer = csv.writer(out, delimiter="\t", lineterminator="\n")
        writer.writerow(["variant", "index", "seed", "kind", *fields, "entry_mps"])
        for key in ("mpc21", "original", "gate", "fixed"):
            if key == "fixed" and scale is None:
                scale = round(rms["gate"]/rms["original"], 2)
            rows, rms[key] = evaluate(cases, None if key == "mpc21" else policy, args.jobs,
                                      gate=key == "gate", scale=scale if key == "fixed" else 1.)
            runs[key] = rows
            for i, (case, row) in enumerate(zip(cases, rows, strict=True)):
                writer.writerow([key, i, case["seed"], case["kind"], *(row[k] for k in fields),
                                 row["road"]["entry_mps"]])
            print(key, "passed", sum(m["pass"] for m in rows), "of", count, "wheel RMS", rms[key])
    print("scale", scale)
    results = dict(split=args.split, seed=seed, difficulty=.4, count=count, scale=scale, wheel_rms=rms,
                   actor_sha256=hashlib.sha256(ACTOR.read_bytes()).hexdigest(),
                   plan_sha256=hashlib.sha256(plan.encode()).hexdigest(),
                   pairs={key: compare(runs["mpc21"], rows) for key, rows in runs.items() if key != "mpc21"})
    (folder/"summary.json").write_text(json.dumps(results, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
