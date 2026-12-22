"""E2.5 各轮 DAgger。各学生只收集自己走出的状态，教师不接管。"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from bc_data import check_split, fields, masks, plan
from bc_eval import table, weights
from e0 import ROOT, new_run_target
from shadow import collect, digest
from student import CAPS, CHANNELS, HISTORY, INPUTS, SIZE

START = 1249001
SEEDS = range(START, START+3)
VERSION = "dagger1"
BLOCKS = 8


def baseline(seed):
    if seed not in SEEDS:
        raise ValueError("无效学生种子")
    ref = ROOT/"reference"
    model = ref/"rl-e2/bc200.npz" if seed == START else ref/f"rl-e25/seed{seed-START+1}.npz"
    with (ref/"rl-e22/summary.tsv").open() as f:
        row = next(r for r in csv.DictReader(f, delimiter="\t") if r["model"] == f"full-200-60-{seed}")
    if hashlib.sha256(model.read_bytes()).hexdigest() != row["sha256"]:
        raise ValueError("E2 权重与选定种子不符")
    return model


def source_model(seed, version):
    if version == VERSION:
        return baseline(seed)
    if version not in ("dagger2", "stand2") or seed not in SEEDS:
        raise ValueError("无效采集配置")
    src = ROOT/"reference/rl-e25c"
    path = src/f"taper-{seed}.npz"
    with (src/"training.tsv").open() as f:
        row = next(r for r in csv.DictReader(f, delimiter="\t")
                   if r["mode"] == "taper" and int(r["seed"]) == seed)
    if hashlib.sha256(path.read_bytes()).hexdigest() != row["sha256"]:
        raise ValueError("第一轮降权模型与归档不符")
    return path


def scenarios(version=VERSION):
    groups = {VERSION: plan(VERSION, BLOCKS)}
    if version != VERSION:
        groups.update(dagger2=plan("dagger2", BLOCKS), stand2=plan("stand2", 1))
    cases = plan("pilot", 1)+plan("train", BLOCKS)+plan("valid", 1)
    check_split(cases+[c for group in groups.values() for c in group])
    return groups[version]


def bands(t, row):
    # Offline loss weights only. Durations never enter the observation.
    if row["end"] == "time":
        return np.full(len(t), 3, dtype=np.int8)
    remaining = round(row["duration_s"]*1e6)-t
    if np.any(remaining <= 0):
        raise ValueError("终止后仍有标签")
    return np.searchsorted([200000, 500000, 1000000], remaining).astype(np.int8)


def training_rows(state, f, row):
    if "handover_ms" in row or "teacher_replay" in row or not row["valid"] or row["end"] == "numeric":
        raise ValueError("禁止用接管、回放或无效局训练")
    n = row["decisions"]
    if state.shape != (n, INPUTS+4) or not np.isfinite(state).all():
        raise ValueError("学生样本无效")
    np.testing.assert_array_equal(f["t"], np.arange(n)*5000)
    k = HISTORY-CHANNELS+26
    np.testing.assert_array_equal(state[:, k:k+4], (f["previous"]/CAPS).astype("f"))
    clean, recovery, protected = masks(f)
    take = clean | recovery
    label = f["limited"]/CAPS
    if not np.isfinite(label).all() or (abs(label) > 1).any():
        raise ValueError("教师标签越界")
    x = np.column_stack((state[take, :INPUTS], label[take].astype("f")))
    tail = bands(f["t"], row)[take]
    counts = dict(clean=int(clean.sum()), recovery=int(recovery.sum()), protected=int(protected.sum()),
                  **{k: int((tail == j).sum()) for j, k in enumerate(("last200", "to500", "to1000", "other"))})
    return x, tail, counts


def gather(folder, seed, jobs, version=VERSION):
    cases = scenarios(version)
    model = source_model(seed, version)
    p = weights(model)
    if p["hz"] != 200 or not p["ema"] or len(p["weights"]) != SIZE:
        raise ValueError("需要完整观测的 200 Hz E2 学生")
    folder.mkdir(parents=True)
    notes, rows = [], []
    for start in range(0, len(cases), jobs):
        group = cases[start:start+jobs]
        batch = collect(group, p["weights"], jobs, record=False, stand=version == "stand2")
        for j, (case, r) in enumerate(zip(group, batch.rows, strict=True)):
            n = r["decisions"]
            states, labels = batch.states[j, :n], batch.labels[j, :n]
            if version == "stand2" and states[:, HISTORY-CHANNELS+34:HISTORY-CHANNELS+36].any():
                raise ValueError("站立指令非零")
            _, _, counts = training_rows(states, batch.label(j), r)
            notes.append(dict(**case, metrics=r, **counts))
            rows.append(dict(seed=seed, id=case["id"], kind=case["spec"]["kind"], end=r["end"],
                             duration_s=r["duration_s"], decisions=n, **counts,
                             states=digest(states), labels=digest(labels)))
        np.save(folder/f"x-{start}.npy", batch.states)
        np.save(folder/f"audit-{start}.npy", batch.labels)
    table(folder/"samples.tsv", rows)
    info = dict(version=version, seed=seed, model=hashlib.sha256(model.read_bytes()).hexdigest(),
                jobs=jobs, schema=batch.schema, rows=notes)
    (folder/"manifest.json").write_text(json.dumps(info, allow_nan=False)+"\n")
    print(seed, len(cases), sum(r["end"] == "time" for r in rows), "complete",
          sum(r["clean"]+r["recovery"] for r in rows), "labels", flush=True)


def cli():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=24)
    ap.add_argument("--split", choices=(VERSION, "dagger2", "stand2"), default=VERSION)
    args = ap.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    for seed in SEEDS:
        gather(args.out/str(seed), seed, args.jobs, args.split)


if __name__ == "__main__":
    cli()
