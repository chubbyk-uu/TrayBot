"""核对已结束的纯 PPO 训练。固定末批 EMA、预先固定的 30 场及完整失败清单。"""
import argparse
import gzip
import hashlib
import json
import shutil
from collections import Counter
from pathlib import Path

import numpy as np
from v76free_course import BATCHES, course
from v76free_eval import actors
from v76pure_eval import save
from v76pure_report import read
from v76pure_road_report import pack
from v76tray import SHA
from v76tray_idle import analyze
from v76tray_eval import cases
from v76tray_park import BASE, gates, pair, summarize


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(root, dest):
    cfg = json.loads((root/"config.json").read_text())
    stage, total = cfg["stage"], cfg["steps"]
    assert total == BATCHES[stage] and cfg["stream"] == 0
    assert cfg["chassis_sha"] == SHA
    assert sha(root/"tray-initial.npy") == cfg["tray_sha"]
    if stage == "2b":
        assert sha(BASE/"ema.npy") == cfg["tray_sha"]
    elif stage == "3":
        assert sha(BASE.parent/"tray-road"/"ema.npy") == cfg["tray_sha"]
        assert (cfg["branch"] == "joint") == ("chassis" in cfg["lr"])
        if cfg["branch"] == "joint":
            assert sha(root/"chassis-initial.npy") == SHA
    updates = read(root/"updates.tsv")
    assert len(updates) == total
    summary = []
    for head in cfg["lr"]:
        for n, r in enumerate(updates, 1):
            assert int(r["batch"]) == n and int(r["all_n"]) == 6144
            assert (r["warmup"] == "True") == (n <= cfg["warmup"])
            if stage == "2b":
                assert float(r["common"]) == float(r["diff"]) == 0
            assert float(r[head+"_ratio_error"]) < 2e-4
            if n <= cfg["warmup"]:
                assert int(r[head+"_steps"]) == 0
            for k, v in r.items():
                if k.startswith(head+"_") and k.endswith("_kl") and v:
                    assert float(v) <= (.005 if head == "chassis" else .01)
        for i in range(0, total, 50):
            block = updates[i:i+50]
            summary.append(dict(batch=i+50, head=head, steps=sum(int(r[head+"_steps"]) for r in block),
                                reduced=sum(int(r[head+"_halves"])>0 for r in block),
                                rejected=sum(int(r[head+"_rejected"]) for r in block),
                                ratio=max(float(r[head+"_ratio_error"]) for r in block),
                                max_kl=max((float(v) for r in block for k,v in r.items()
                                            if k.startswith(head+"_") and k.endswith("_kl") and v), default=0),
                                **{k:np.mean([float(r[k]) for r in block]) for k in
                                   ("reward", "ev", "rms_mm", "sample_s", "update_s", "speed", "yaw")}))
    save(dest/"windows.tsv", summary)
    with gzip.open(root/"course.jsonl.gz","rt") as f:
        banks = [json.loads(line) for line in f]
    assert len(banks) == total//50
    coverage, fast = [], Counter()
    for i, bank in enumerate(banks):
        level, specs = course(stage, i)
        assert bank == dict(bank=i, level=level, specs=specs)
        rows = read(root/f"episodes-{i:03d}.tsv.gz")
        values = read(root/f"values-{i:03d}.tsv")
        index = {str(s["seed"]): s for s in specs}
        for r in rows:
            if (r["group"]=="script" and r["task"]=="turn" and index[r["seed"]]["speed"]>=2.95
                    and int(r["fast"]) and (int(r["turn_left"]) or int(r["turn_right"]))):
                fast[r["height"],r["mode"]] += 1
        for group, n in Counter(s["group"] for s in specs).items():
            g = [r for r in rows if r["group"]==group]
            v = [r for r in values if r["group"]==group]
            assert sum(int(r["steps"]) for r in g) == sum(int(r["n"]) for r in v) == n*6400
            failures = sum(r["end"] not in ("bank","time") for r in g)
            assert sum(int(r["failures"]) for r in v) == failures
            err = sum(float(r["err"]) for r in v)/(n*6400)
            mse = sum(float(r["err2"]) for r in v)/(n*6400)
            var = sum(float(r["target2"]) for r in v)/(n*6400) - (
                sum(float(r["target"]) for r in v)/(n*6400))**2
            coverage.append(dict(bank=i, group=group, lanes=n, steps=n*6400, attempts=len(g),
                time=sum(r["end"]=="time" for r in g), failures=failures,
                rim=sum(r["end"]=="rim" for r in g), tilt=sum(r["end"]=="tilt" for r in g),
                hold128=sum(r["task"]=="hold" and bool(r["mm128"]) for r in g),
                recovery40=sum(int(r["event_steps"])==40 for r in g),
                fast_turn_designs=len({(r["height"],r["mode"]) for r in g if r["task"]=="turn"
                     and index[r["seed"]]["speed"]>=2.95 and int(r["fast"]) and
                     (int(r["turn_left"]) or int(r["turn_right"]))}),
                **{k:sum(int(r[k]) for r in g) for k in ("fast","full_turn","restart","entered",
                   "turn_entry","air_ms_l","air_ms_r","landed","pushed","missing","reacquire")},
                critic_bias=err, critic_rmse=mse**.5, gae_ev=1-(mse-err**2)/var if var>1e-6 else None))
    assert sum(r["failures"] for r in coverage) == sum(int(r["failures"]) for r in updates)
    save(dest/"coverage.tsv", coverage)
    save(dest/"fast.tsv", [dict(height=h,mode=m,episodes=fast[h,m]) for h,m in sorted(fast)])
    return cfg


def archive(d, name, out):
    root, final = d/name, d/(name+"-final")
    out.mkdir()
    cfg = verify(root, out)
    checkpoint = root/f'batch-{cfg["steps"]:04d}'
    joint = "chassis" in cfg["lr"]
    for filename in ("config.json", "elapsed.txt", "first-failure.npz", "course.jsonl.gz"):
        shutil.copy(root/filename, out)
    if cfg["stage"] == "3":
        for b in (1,51):
            shutil.copy(root/f"rollout-{b}.sha256",out)
        shutil.copy(root/"values-000.tsv", out/"warmup.tsv")
    for file in checkpoint.glob("*.npy"):
        shutil.copy(file, out)
    pack(root/"updates.tsv",out/"updates.tsv.gz")
    # Original 2a evaluator additionally includes the zero-target control.
    with (final/"scores.tsv").open() as src, gzip.open(out/"scores.tsv.gz","xt") as dst:
        dst.writelines(line for line in src if not line.startswith("level\t"))
    rows = read(out/"scores.tsv.gz")
    assert len(rows) == 772
    save(out/"summary.tsv", [r for r in read(final/"summary.tsv") if r["arm"]!="level"])
    save(out/"gates.tsv", gates(read(out/"summary.tsv")))
    pairs = pair(read(BASE/"scores.tsv.gz"), rows, read(BASE/"pairs.tsv.gz"))
    assert len(pairs) == 386
    save(out/"groups.tsv",summarize(pairs))
    save(out/"vs-2a.tsv",pairs)
    progress = []
    for screen in sorted(d.glob(name+"-q*/summary.tsv")):
        progress.append(dict(batch=int(screen.parent.name.split("-q")[-1]), **read(screen)[0]))
    progress.extend(dict(batch=cfg["steps"], **r) for r in read(out/"summary.tsv")
                    if r["arm"]=="ema" and r["half"]=="False")
    save(out/"progress.tsv", sorted(progress,key=lambda r:r["batch"]))
    # Diagnostics are independent of the score. Compare post-32 s drift and high-frequency torque.
    main = next(c for c in cases() if c[0]=="park/830-fixed_mass")
    w, _ = actors(out, "ema", joint)
    save(out/"idle.tsv", [r for half in (False,True)
                          for r in analyze((w, out/"ema.npy", name, half, main))])
    # Keep compact high-resolution failure extracts. The full traces are reproducible via --source.
    for r in rows:
        if r["arm"] != "ema" or r["passed"] == "True":
            continue
        file = final/f'{int(r["half"]=="True")}-{r["id"].replace("/", "_")}.npz'
        if not file.exists():
            continue
        with np.load(file) as z:
            np.savez_compressed(out/file.name, last=z["last"], trace=z["trace"][::5])
    if name == "road":
        shutil.copy(d/"probe.tsv",out)
        for fn in ("phases.tsv", "brake-plane.tsv", "q1000-brake_3.0_267.npz",
                   "2a-brake_3.0_267.npz", "2b-brake_3.0_267.npz"):
            shutil.copy(d/"road-detail"/fn, out)
    if (d/(name+"-F")).exists():
        for f in ("matched","pairs"):
            pack(d/(name+"-F")/(f+".tsv"), out/(f+"-F.tsv.gz"))
    with (out/"SHA256SUMS").open("x") as f:
        for path in sorted(out.iterdir()):
            if path.name!="SHA256SUMS":
                print(sha(path), path.name, sep="  ", file=f)
    print(name, len(rows), "rows", len(pairs), "pairs")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root",type=Path)
    cli.add_argument("name")
    cli.add_argument("out",type=Path)
    a = cli.parse_args()
    archive(a.root, a.name, a.out)
