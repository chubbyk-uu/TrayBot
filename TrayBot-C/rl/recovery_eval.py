"""用冻结开发清单复核最后一轮纠错，保留三颗种子与两档步长。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path

from bc_eval import table, weights
from dagger import SEEDS
from e0 import ROOT, STAND, load_plan, new_run_target
from eval_dagger import motor_stats, scores, timing, windows
from student import sample
from vibration import response_tables


def run(root, out):
    out.mkdir(parents=True)
    with (ROOT/"reference/rl-e25f/scores.tsv").open() as f:
        baseline = {(int(r["seed"]),r["half"],r["id"]):r for r in csv.DictReader(f,delimiter="\t") if r["mode"]=="noise"}
    models = [("recovery",s,root/f"third/recovery-{s}/bc-0060.npz") for s in SEEDS]
    stats, roads, jitter = [], [], []
    for _, seed, path in models:
        p = weights(path)
        for half in (False,True):
            tag = dict(seed=seed,half=half)
            folder = root/("half" if half else "normal")/f"recovery-{seed}-bc-0060"
            cases = scores(folder)
            rows, _, trace = sample([dict(STAND["spec"],half=half)],stand=True,trace=True,**p)
            if len(trace) != 16000:
                raise ValueError("站立未完成")
            stats.append(dict(**tag,stand=rows[0]["pass"],ball_mm=rows[0]["ball_rms_mm"],
                              **motor_stats(trace[12000:,9:13],True)))
            for k,r in cases.items():
                old = baseline[seed,str(half),k]
                roads.append(dict(**tag,id=k,passed=r["pass"],base_pass=old["passed"],end=r["end"],
                                  entry_mps=r["road"]["entry_mps"],covered=r["road"]["covered"],
                                  off_map=r["road"]["off_map"],positive_J=sum(r["cost"]["positive_J"]),
                                  **{j:r[j] for j in ("ball_rms_mm","ball_peak_mm","speed_mae","yaw_mae","stop_mae","max_tilt_deg")}))
            if half:
                continue
            todo = [c for c in load_plan() if c["id"].startswith("local/") or
                    (c["id"].startswith("flat/") and c["spec"].get("maneuver","straight") in ("straight","brake"))]
            def replay(c, p=p, cases=cases):
                return windows(c,p,cases[c["id"]],True,True)[0]
            with ThreadPoolExecutor(len(todo)) as pool:
                for items in pool.map(replay,todo):
                    jitter.extend(dict(**tag,**i) for i in items)
    table(out/"scores.tsv",roads)
    table(out/"stand.tsv",stats)
    table(out/"jitter.tsv",jitter)
    table(out/"timing.tsv",timing(models))
    response_tables(models,out)
    print("passed",sum(i["passed"] for i in roads),"of",len(roads),"windows",len(jitter))


if __name__ == "__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run",type=Path,required=True)
    ap.add_argument("--out",type=Path,required=True)
    a=ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.run,a.out)
