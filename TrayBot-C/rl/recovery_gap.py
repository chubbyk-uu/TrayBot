"""E2.5-G 同场比较原教师、200 Hz 保持、独立学生和影子教师接管。"""
import argparse
import csv
from pathlib import Path

import numpy as np

from bc_data import masks
from bc_eval import table, weights
from dagger import SEEDS
from e0 import ROOT, load_plan, new_run_target
from shadow import collect


def archive(path):
    with (ROOT/"reference"/path).open() as f:
        return list(csv.DictReader(f, delimiter="\t"))


def inspect(c, batch, i, tag, out):
    v, a, r = batch.trajectory(i), batch.label(i), batch.rows[i]
    k = c["id"]
    start = r["road"]["entry_s"]
    target = c["spec"]["speed"]
    dt = .0005 if tag["half"] else .001
    t = v["t"] * 1e-6
    speed = np.r_[0., v["motion"][:-1, 0]]
    err = abs(speed-target)
    key = dict(**tag, id=k, end=r["end"], entry_s=start, entry_mps=r["road"]["entry_mps"])
    ma = err[(v["t"] >= 4500000) & (v["t"] < 5800000)]
    if len(ma) == round(1.3/dt):
        np.testing.assert_allclose(ma.mean(), r["speed_mae"], atol=1e-10)
    key.update(**{j: r[j] for j in ("speed_mae", "yaw_mae", "stop_mae", "ball_rms_mm", "ball_peak_mm")})
    if start is None or t[-1]+dt < start+1:
        raise ValueError(f"入段窗口不完整 {key}")
    delta = v["t"]-round(start*1e6)
    pre = (delta >= -1000000) & (delta < 0)
    post = (delta >= 0) & (delta < 1000000)
    key.update(pre_mae=err[pre].mean(), post_mae=err[post].mean(),
               first200=err[post & (delta < 200000)].mean(), last800=err[post & (delta >= 200000)].mean(),
               drop_mps=target-speed[post].min(), peak_mm=1000*np.linalg.norm(v["ball"][post], axis=1).max())
    # Time from the largest error in the first 200 ms to the first sustained 100 ms below 0.05 m/s.
    ix = np.flatnonzero(post)[0]
    worst = ix+err[ix:ix+round(.2/dt)].argmax()
    n = round(.1/dt)
    bad = np.r_[0, np.cumsum(err[worst:ix+round(1/dt)] > .05)]
    ok = np.flatnonzero(bad[n:] == bad[:-n])
    key["recovered_ms"] = round((worst-ix+ok[0])*dt*1000, 2) if len(ok) else "NA"
    for j, name in enumerate(("left", "right")):
        key[name+"_air_ms"] = 1000*dt*(v["touch"][post, j] == 0).sum()
        key[name+"_torque"] = np.sqrt(np.mean(v["applied"][post, j]**2))
        key[name+"_limit_ms"] = 1000*dt*(abs(v["limited"][post, j]) >= 7.999).sum()
    for j, name in enumerate(("pitch", "roll")):
        key[name+"_peak_deg"] = np.rad2deg(abs(v["attitude"][post, j]).max())
        key[name+"_joint_deg"] = np.rad2deg(abs(v["joint"][post, j]).max())
    clean, recovery, _ = masks(a)
    valid = (a["t"] >= round(start*1e6)) & (a["t"] < round(start*1e6)+1000000) & (clean|recovery)
    diff = a["limited"][valid] - a["driver_limited"][valid]
    key["labels"] = len(diff)
    for name, d in zip(("common", "diff", "pitch", "roll"),
                       (.5*(diff[:, 0]+diff[:, 1]), .5*(diff[:, 1]-diff[:, 0]), diff[:, 2], diff[:, 3])):
        key["shadow_"+name] = np.sqrt(np.mean(d*d)) if len(diff) else "NA"
    if tag["model"] == "student" and r["speed_mae"] > .1:
        label = f'{tag["seed"]}-{tag["half"]}-{k.replace("/", "-")}'
        np.savez_compressed(out/(label+".npz"), **{j: x[pre|post] for j,x in v.items()},
                            teacher=a["limited"][valid], teacher_t=a["t"][valid])
    return key


def run(folder, out, jobs):
    out.mkdir(parents=True)
    check = {(int(i["seed"]), i["half"], i["id"]): i for i in archive("rl-e25f/scores.tsv") if i["mode"]=="noise"}
    entries = []
    for half in (False, True):
        plan = [dict(c, spec=dict(c["spec"], half=half)) for c in load_plan()]
        ref = {(i["variant"], i["id"]): i for i in archive("rl-e0/"+("half" if half else "cases")+".tsv")}
        for model, seed, switch in [("native", SEEDS[1], (0, 500)), ("clip200", SEEDS[1], (0, 200))]+[
            (m, s, f) for s in SEEDS for m,f in (("student",None),("take200",(4500,200)),("take500",(4500,500)))]:
            selected = [c for c in plan if not model.startswith("take") or check[seed,str(half),c["id"]]["passed"]=="False"]
            w = weights(folder/f"bounded-{seed}.npz")["weights"]
            for j in range(0, len(selected), jobs):
                part = selected[j:j+jobs]
                b = collect(part,w,jobs,switches=[switch]*len(part) if switch else ())
                for i,c in enumerate(part):
                    r = b.rows[i]
                    if not model.startswith("take"):
                        base = check[seed,str(half),c["id"]] if not switch else ref[model,c["id"]]
                        for k in ("speed_mae","ball_rms_mm","ball_peak_mm","yaw_mae","stop_mae"):
                            if float(base[k]) != r[k]:
                                raise ValueError((model,c["id"],k,base[k],r[k]))
                    tag = dict(model=model, seed=seed if model not in ("native","clip200") else 0, half=half)
                    row = inspect(c,b,i,tag,out)
                    # A teacher intervention is never counted as a student success.
                    row["within_limits"] = (r["end"]=="time" and r["road"]["covered"] and not r["road"]["off_map"]
                        and r["speed_mae"]<=.1 and r["yaw_mae"]<=.1 and r["stop_mae"]<=.05
                        and r["ball_peak_mm"]<=100 and r["ball_rms_mm"]<=30)
                    if not model.startswith("take") and row["within_limits"] != (base["passed" if not switch else "pass"]=="True"):
                        raise RuntimeError("原评分不符")
                    entries.append(row)
                del b
    table(out/"recovery.tsv",entries)
    print(len(entries),"scored and diagnostic windows")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--weights",type=Path,required=True)
    ap.add_argument("--out",type=Path,required=True)
    ap.add_argument("--jobs",type=int,default=24)
    args = ap.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    run(args.weights,args.out,args.jobs)
