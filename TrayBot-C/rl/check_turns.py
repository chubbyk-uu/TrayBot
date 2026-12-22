"""连续六次 S 弯，区分有限路面越界与航向积分饱和。"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from bc_eval import table, weights
from check_heading import bounded_copy
from dagger import SEEDS
from e0 import ROOT, load_plan, new_run_target
from student import native

ARCHIVE = ROOT/"reference/rl-e25f"


def run(out):
    out.mkdir(parents=True)
    with (ARCHIVE/"scores.tsv").open() as f:
        reference = {(int(r["seed"]), r["half"], r["id"]): r for r in csv.DictReader(f, delimiter="\t")
                     if r["mode"] == "noise"}
    cases = [(h, c) for h in (False, True) for c in load_plan() if c["spec"].get("maneuver") == "slalom"]
    specs = json.dumps([dict(c["spec"], half=h) for h, c in cases])
    rows = []
    for seed in SEEDS:
        source = ARCHIVE/f"noise-{seed}.npz"
        dest = out/f"bounded-{seed}.npz"
        bounded_copy(source, dest)
        for plane in (False, True):
            for model, path in (("noise", source), ("bounded", dest)):
                p = weights(path)
                if p["hz"] != 200 or not p["ema"]:
                    raise ValueError("需要 200 Hz 带记忆的学生模型")
                reports = json.loads(native.student_turns(str(ROOT), specs, p["weights"], plane))
                for (half, c), report in zip(cases, reports, strict=True):
                    name = c["id"]
                    cycles = report["rows"]
                    if not plane:
                        ref = reference[seed, str(half), name]
                        for key in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae"):
                            if cycles[0][key] != float(ref[key]):
                                raise ValueError(f"首段与开发路测不一致 {name} {key}")
                    tag = dict(model=model, seed=seed, half=half, id=name, plane=plane)
                    rows.extend(dict(**tag, **r) for r in cycles)
                    if report["tail"]:
                        key = f"{model}-{seed}-{half}-{name.replace('/', '-')}-{plane}"
                        np.savez_compressed(out/f"{key}.npz", tail=np.array(report["tail"]),
                                            fields=["t", "xl", "xr", "yl", "yr", "lean", "ball_x", "ball_y", "heading"])
    table(out/"turns.tsv", rows)
    print(len(rows), "segments", sum(r["end"] == "time" for r in rows), "finished",
          sum(r["clipped"] for r in rows), "clipped samples")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if not new_run_target(args.out):
        ap.error("需要 run/ 下的新目录")
    run(args.out)
