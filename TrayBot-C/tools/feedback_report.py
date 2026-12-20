"""按原命令配对比较 V2.1 与研究反馈。共同通过局衡量控球代价，全部局保留失败。"""
import argparse
import csv
import hashlib
import json
import shlex
from collections import Counter
from pathlib import Path
from statistics import mean

import numpy as np

from generalization import validation_v22
from reproduce import ROOT, options
from v21 import cases


def read(path):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    table = {r["id"]: r for r in rows}
    if not table or len(table) != len(rows):
        raise ValueError(f"空表或重复工况 {path}")
    return table


def summary(pairs):
    outcomes = Counter((a["pass"], b["pass"]) for a, b in pairs)
    return dict(count=len(pairs), baseline=sum(a["pass"] == "True" for a, b in pairs),
                candidate=sum(b["pass"] == "True" for a, b in pairs),
                gained=outcomes["False", "True"], lost=outcomes["True", "False"])


def compare(base, candidate):
    if not base or base.keys() != candidate.keys():
        raise ValueError("两组工况不一致")
    flag = shlex.split(next(iter(candidate.values()))["cmd"])[-1]
    if flag not in ("--impact-feedback", "--weighted-feedback"):
        raise ValueError("候选程序未启用研究反馈")
    digest = hashlib.sha256()
    pairs = []
    for key in sorted(base):
        a, b = base[key], candidate[key]
        if (a["model_sha256"] != b["model_sha256"] or a["kind"] != b["kind"] or
                shlex.split(a["cmd"]) + [flag] != shlex.split(b["cmd"]) or
                any(r["pass"] not in ("True", "False") for r in (a, b))):
            raise ValueError(f"模型、命令或记录不一致 {key}")
        digest.update(f'{key}\t{a["model_sha256"]}\t{a["replay_sha256"]}\t{b["replay_sha256"]}\n'.encode())
        pairs.append((a, b))
    common = [(a, b) for a, b in pairs if a["pass"] == b["pass"] == "True"]
    entries = [abs(float(a["entry_mps"]) - float(b["entry_mps"])) for a, b in pairs
               if a["entry_mps"] and b["entry_mps"]]
    fields = ("ball_peak_mm", "ball_rms_mm", "inside_15_fraction", "speed_mae", "yaw_mae")
    return {
        "flag": flag, "paired_sha256": digest.hexdigest(), **summary(pairs),
        "end": [dict(Counter(p[i]["end"] for p in pairs)) for i in (0, 1)],
        "entries": len(entries), "max_entry_delta_mps": max(entries, default=None),
        "common": len(common),
        "common_mean": {k: [mean(float(p[i][k]) for p in common) for i in (0, 1)]
                        for k in fields} if common else {},
        "terrain": {kind: summary([p for p in pairs if p[0]["kind"] == kind])
                    for kind in sorted({a["kind"] for a, b in pairs})},
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("baseline", type=Path, help="原控制器 cases.csv")
    p.add_argument("candidate", type=Path, help="候选控制器 cases.csv")
    p.add_argument("--validation-v22", type=int, metavar="SEED", help="核对指定随机组，默认核对原清单")
    args = p.parse_args()
    baseline = read(args.baseline)
    if args.validation_v22 is None:
        source = cases()
        with (ROOT / "reference/v21-road.tsv").open() as f:
            ref = {r["id"]: r for r in csv.DictReader(f, delimiter="\t")}
        if baseline.keys() != source.keys() or baseline.keys() != ref.keys():
            p.error("基线与原清单不一致")
        for k, r in baseline.items():
            cmd = options(k)
            cmd[3] = "mpc21"
            if (shlex.split(r["cmd"]) != cmd or source[k]["model_sha256"] != r["model_sha256"] or
                    any(r[name] != ref[k][name] for name in ("pass", "replay_sha256", "end"))):
                p.error(f"与 V2.1 基线不一致 {k}")
    else:
        expected = validation_v22(args.validation_v22)
        if baseline.keys() != expected.keys() or any(
                shlex.split(baseline[k]["cmd"]) != v for k, v in expected.items()):
            p.error("基线与随机清单命令不一致")
    trial = read(args.candidate)
    result = compare(baseline, trial)
    if args.validation_v22 is not None:
        # Use the frozen generator order, never the CSV row order. Each block
        # has 12 trials and alternates slope direction and some other factors.
        change = [int(trial[k]["pass"] == "True") - int(baseline[k]["pass"] == "True")
                  for k in expected]
        blocks = np.array(change).reshape(-1, 12).sum(axis=1)
        draws = np.random.default_rng(20261220).choice(blocks, (20000, len(blocks)))
        result["blocks"] = {"gained": int(sum(blocks > 0)), "lost": int(sum(blocks < 0)),
                            "same": int(sum(blocks == 0))}
        result["bootstrap_95_pp"] = (100 * np.quantile(
            draws.mean(axis=1) / 12, [.025, .975])).tolist()
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
