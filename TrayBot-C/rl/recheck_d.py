"""核对 V3-D 轮矩统计，减半积分步长复测通过状态改变的场次和标准混合路。"""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean

from course_cases import cases
from course_compare import compare
from probe_d import ACTOR, SPLITS
from batch_c import ROOT, PolicyC, Sample, scenarios


def corrections(folder, plan):
    with (folder/"metrics.jsonl").open() as f:
        rows = [json.loads(line) for line in f]
    if [r["id"] for r in rows] != [r["id"] for r in plan]:
        raise ValueError("需要完整的逐场轮矩记录")
    result = {}
    for phase in ("all", "before", "obstacle"):
        logs = [r["wheel_correction"][phase] for r in rows if phase in r["wheel_correction"]]
        rms = math.sqrt(sum(r["nm2_s"] for r in logs)/sum(r["seconds"] for r in logs))
        result[phase] = dict(n=len(logs), rms=rms, zero=sum(r["nm2_s"] == 0 for r in logs))
    return result


def select(plan, folder):
    changes = compare(folder/"base", folder/"gate")["results"]
    changed = {i for tier, data in changes.items() if "/" not in tier
               for i in data["gained"] + data["lost"]}
    selected = {}
    for case in plan:
        key, s = case["id"], case["spec"]
        if key in changed or (s["kind"] == "route" and s["speed"] == 1.2 and s["length"] == 6.):
            selected[key] = s
    test = json.loads((folder/"test/summary.json").read_text())
    inputs = scenarios("test", *SPLITS["test"], difficulty=.4)
    if inputs != json.loads((folder/"test/plan.json").read_text()):
        raise ValueError("新样本与冻结方案不符")
    pair = test["pairs"]["gate"]
    for index in sorted(pair["gained"] + pair["lost"]):
        selected[f"test/{index}"] = inputs[index]
    return selected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True, help="已完成四组公开对照和 test 的目录")
    parser.add_argument("--jobs", type=int, default=24)
    args = parser.parse_args()
    folder = args.run.resolve()
    if ROOT/"run" not in folder.parents or not 1 <= args.jobs <= 128:
        parser.error("需要 run/ 内的实验目录和 1～128 个工作线程")
    plan = cases()
    selected = select(plan, folder)
    stats = {k: corrections(folder/k, plan) for k in ("original", "fixed", "gate")}
    out = folder/"recheck"
    out.mkdir()
    (out/"correction.json").write_text(json.dumps(stats, indent=2, allow_nan=False)+"\n")
    fields = ("pass", "end", "ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae", "decisions")
    with (out/"half.tsv").open("x", newline="") as f:
        writer = csv.writer(f, delimiter="\t", lineterminator="\n")
        writer.writerow(["variant", "id", "seed", *fields, "entry_mps", "physics"])
        for label, policy in (("mpc21", None), ("gate", PolicyC.load(ACTOR))):
            routes = []
            items = list(selected.items())
            for i in range(0, len(items), args.jobs):
                chunk = items[i:i + args.jobs]
                batch = Sample([dict(s, half=True) for _, s in chunk], policy, jobs=args.jobs,
                               gate=policy is not None)
                batch.validate()
                for (key, spec), row in zip(chunk, batch.metrics, strict=True):
                    writer.writerow([label, key, spec["seed"], *(row[k] for k in fields),
                                     row["road"]["entry_mps"], row["counts"]["physics"]])
                    if "/route/" in key and spec["speed"] == 1.2 and spec["length"] == 6.:
                        routes.append(row)
            print(label, "standard", sum(r["pass"] for r in routes), "/", len(routes),
                  "RMS", mean(r["ball_rms_mm"] for r in routes))


if __name__ == "__main__":
    main()
