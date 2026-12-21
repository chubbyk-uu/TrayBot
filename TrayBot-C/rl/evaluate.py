"""冻结权重后，在同一组新工况上关闭探索噪声，逐场与原生 V2.1 比较。"""
import argparse
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path
from statistics import mean

import numpy as np

from batch import Batch, Policy, ROOT, scenarios
from batch_c import PolicyC, Sample


def load_actor(path):
    if path.suffix == ".npz":
        with np.load(path, allow_pickle=False) as data:
            if data["schema"].item() == 3:
                return PolicyC.load(path)
    return Policy.load(path)


def compare(base, trial):
    if not base or len(base) != len(trial):
        raise ValueError("incomplete pair")
    pairs = list(zip(base, trial))
    common = [(a, b) for a, b in pairs if a["pass"] and b["pass"]]
    speeds = [(a["road"]["entry_mps"], b["road"]["entry_mps"]) for a, b in pairs
              if a["road"]["entry_mps"] is not None and b["road"]["entry_mps"] is not None]
    result = dict(count=len(base), passed=[sum(x["pass"] for x in side) for side in (base, trial)],
                  gained=[i for i, (a, b) in enumerate(pairs) if not a["pass"] and b["pass"]],
                  lost=[i for i, (a, b) in enumerate(pairs) if a["pass"] and not b["pass"]],
                  failures=[dict(Counter(m["end"] for m in side if not m["pass"])) for side in (base, trial)],
                  common_pass=len(common), entry_pairs=len(speeds))
    if speeds:
        result.update(entry_change=mean(b - a for a, b in speeds),
                      max_entry_difference=max(abs(b - a) for a, b in speeds))
    if common:
        for k in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae"):
            result[k] = [mean(m[k] for m in side) for side in zip(*common)]
    return result


def write_pairs(path, cases, base, trial):
    fields = ("pass", "end", "ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae")
    with path.open("x", newline="") as f:
        table = csv.writer(f, delimiter="\t", lineterminator="\n")
        table.writerow(["index", "seed", "kind", "side", "target_mps"] +
                       [prefix + k for prefix in ("mpc21_", "ppo_") for k in (*fields, "entry_mps")])
        for index, (case, a, b) in enumerate(zip(cases, base, trial, strict=True)):
            row = [index, case["seed"], case["kind"], case.get("side", "both"), case["speed"]]
            for m in (a, b):
                row.extend(m[k] for k in fields)
                row.append(m["road"]["entry_mps"])
            table.writerow(row)


def evaluate(cases, weights, out, jobs, baseline=None):
    results = []
    for start in range(0, len(cases), jobs):
        sampler = Sample if isinstance(weights, PolicyC) else Batch
        batch = sampler(cases[start:start + jobs], weights, jobs=jobs)
        results.extend(batch.metrics)
        with out.open("a") as f:
            for row in batch.metrics:
                print(json.dumps(row, allow_nan=False), file=f)
        batch.validate()
        if baseline is not None:
            for i, row in enumerate(batch.metrics):
                index = start + i
                before = baseline[index]
                if before["pass"] == row["pass"] and not row["terminated"]:
                    continue
                failure = before if row["pass"] else row
                hz = getattr(batch, "hz", 200)
                middle = int(hz * failure["first_violation_s"])
                first, last = max(0, middle - hz//5), min(row["decisions"], middle + hz//5 + 1)
                sl = slice(first, last)
                np.savez_compressed(out.with_name(f"{out.stem}-case-{index}.npz"),
                                    t_us=np.arange(first, last) * (1000000 // hz), obs=batch.obs[i, sl],
                                    delta=batch.delta[i, sl], cost=batch.cost[i, sl])
    return results


def main(args):
    out = args.out.resolve()
    if ROOT / "run" not in out.parents or out.exists():
        raise ValueError("请在 run 下指定新的输出目录")
    if not 1 <= args.jobs <= 128 or (args.split != "dev" and len(args.actor) != 1):
        raise ValueError("invalid batch or more than one candidate on holdout")
    if args.split == "routes":
        if args.seed is not None or args.count is not None:
            raise ValueError("标准混合路固定为 16 场，种子 0")
        cases = [dict(kind="route", speed=1.2, length=6., grade=g, mm=h, seed=0)
                 for g in (4, 8, 12, 16) for h in (5, 10, 15, 20)]
    else:
        if args.seed is None:
            raise ValueError("请给出随机工况种子")
        cases = scenarios(args.split, args.seed, args.count if args.count is not None else 48)
    actors = [(p, load_actor(p)) for p in args.actor]
    out.mkdir(parents=True)
    config = dict(split=args.split, seed=args.seed, cases=cases, actors=[
        dict(name=p.name, sha256=hashlib.sha256(w.weights.tobytes()).hexdigest(),
             file_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
             **(dict(hz=w.hz, caps=w.caps, trim=w.trim) if isinstance(w, PolicyC) else
                dict(mirror=w.mirror, rate_weighted=w.rate_weighted)))
        for p, w in actors])
    (out / "config.json").write_text(json.dumps(config, indent=2))
    base = evaluate(cases, None, out / "baseline.jsonl", args.jobs)
    for i, (p, weights) in enumerate(actors):
        trial = evaluate(cases, weights, out / f"candidate-{i}.jsonl", args.jobs, base)
        stats = compare(base, trial)
        write_pairs(out / f"pairs-{i}.tsv", cases, base, trial)
        (out / f"summary-{i}.json").write_text(json.dumps(stats, indent=2, allow_nan=False))
        print(p.name, json.dumps(stats), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--actor", type=Path, nargs="+", required=True)
    parser.add_argument("--split", choices=["dev", "test", "routes"], required=True)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--count", type=int)
    parser.add_argument("--jobs", type=int, default=12)
    main(parser.parse_args())
