"""与 V7.5-F 在开发道路上同场比较。共同窗口截到双方先结束的一拍。"""
import argparse
import hashlib
import io
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import REF, check
from v74 import engine
from v75f import RAPID, SCALE, pack
from v761b_eval import roads
from v76pure_eval import save
from v76pure_report import read
from v76tray_eval import simulate

FOLDER = REF / "rl-v75f/f3"
METRICS = ("rms", "peak", "speed", "yaw", "stop")


def baseline(out):
    out.mkdir()
    cfg = json.loads((FOLDER/"config.json").read_text())
    w = pack(scale=SCALE)
    stream = io.BytesIO()
    np.save(stream, w)
    check(hashlib.sha256(stream.getvalue()).hexdigest() == cfg["actor"] and RAPID == cfg["features"], "F")
    model = engine(RAPID)
    flat = read(FOLDER/"dev.tsv")
    for half in (False, True):
        archived = {r["id"]: r for r in flat if r["half"] == str(half)}
        check(len(archived) == 48, "F cases")
        for i in range(0, 48, 12):
            batch = roads()[i:i+12]
            m, data = model([dict(s, half=half) for name, s in batch], w)
            for (name, spec), r, t in zip(batch, m, data, strict=True):
                a = archived[name]
                check((str(r["pass"]), r["end"], r["duration_s"]) ==
                      (a["passed"], a["end"], float(a["seconds"])), name)
                for k, metric in zip(METRICS, ("ball_rms_mm", "ball_peak_mm", "speed_mae",
                                              "yaw_mae", "stop_mae"), strict=True):
                    check(r[metric] == (float(a[k]) if a[k] else None), (name, k, r[metric], a[k]))
                x = t[:r["counts"]["physics"]]
                np.save(out/f"{spec['seed']}-{int(half)}.npy", x[:, [0, 1, 8]])
    print("F 96/96")


def window(x, spec, k):
    # The native scorer uses the state at the beginning of each interval.
    def mae(col, target, t1, t2):
        a = x[t1*k-1:min(t2*k, len(x))-1, col]
        return np.abs(a-target).mean() if len(a) else None

    return dict(rms=np.sqrt(np.mean(x[:, 2]**2)), peak=x[:, 2].max(),
                speed=mae(0, spec["speed"], 4500, 5800),
                yaw=mae(1, spec.get("yaw", 0.), 7000, 8500), stop=mae(0, 0., 15000, 16000))


def compare(source, ref, scores, out, workers, joint=False):
    out.mkdir()
    from v76free_eval import actors
    w, tray = actors(source, "ema", joint)
    f = {(a["half"], a["id"]): a for a in read(FOLDER/"dev.tsv")}
    b = {(a["half"], a["id"][5:]): a for a in read(scores) if a["arm"] == "ema" and a["group"] == "road"}
    check(len(f) == 96 and f.keys() == b.keys(), "paired roads")

    def pair(job):
        half, (name, spec) = job
        r, x = simulate(w, tray, half, (name, spec, None), audit=True)
        old, new = f[str(half), name], b[str(half), name]
        check(r["end"] == new["end"] and r["duration_s"] == float(new["seconds"]) and
              r["ball_rms_mm"] == float(new["rms"]) and str(r["pass"]) == new["passed"], name)
        prior = np.load(ref/f"{spec['seed']}-{int(half)}.npy")
        n = min(len(x), len(prior))
        z = np.column_stack((x[:n, 6:8], 1000*np.linalg.norm(x[:n, 2:4], axis=1)))
        result = dict(half=half, id=name, common_s=n*.001/(1+half),
                      fixed28=old["d"] == old["e"] == "True", shared=old["passed"] == new["passed"] == "True",
                      complete=old["end"] == new["end"] == "time",
                      delta=int(new["passed"] == "True") - int(old["passed"] == "True"),
                      delta_finish=int(new["end"] == "time") - int(old["end"] == "time"))
        for tag, s, trace in (("F", old, prior[:n].astype(float)), ("tray", new, z)):
            for k in ("seconds", "end", "passed", "issues", *METRICS):
                result[f"{tag}_{k}"] = s[k]
            for k, value in window(trace, spec, 1+half).items():
                result[f"{tag}_common_{k}"] = value
        return result

    with ThreadPoolExecutor(workers) as pool:
        rows = list(pool.map(pair, [(h, c) for h in (False, True) for c in roads()]))
    save(out/"pairs.tsv", rows)
    summary = []
    for half in (False, True):
        all_cases = [r for r in rows if r["half"] == half]
        for group in ("common", "fixed28", "complete", "shared"):
            g = all_cases if group == "common" else [r for r in all_cases if r[group]]
            if group == "fixed28":
                check(len(g) == 28, "fixed comparison")
            for tag in ("F", "tray"):
                s = dict(half=half, group=group, arm=tag, n=len(g),
                         passed=sum(r[tag+"_passed"] == "True" for r in g),
                         completed=sum(r[tag+"_end"] == "time" for r in g))
                for k in METRICS:
                    col = tag + ("_common_" if group in ("common", "fixed28") else "_") + k
                    values = [float(r[col]) for r in g if r[col] not in (None, "")]
                    s[k+"_n"] = len(values)
                    s[k] = np.mean(values) if values else None
                summary.append(s)
    save(out/"matched.tsv", summary)
    print("paired", len(rows))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("ref", type=Path)
    ap.add_argument("--source", type=Path)
    ap.add_argument("--joint", action="store_true")
    ap.add_argument("--scores", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--workers", type=int, default=12)
    args = ap.parse_args()
    if args.source:
        compare(args.source, args.ref, args.scores, args.out, args.workers, args.joint)
    else:
        baseline(args.ref)
