"""E2.5-C 使用配对的同一批采样顺序，对照等权和终止前降权。"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

import bc
from bc_data import fields, new_run_target
from dagger import SEEDS, VERSION, scenarios, source_model, training_rows
from shadow import digest

WEIGHTS = {"equal": (1., 1., 1., 1.), "taper": (.25, .5, .75, 1.)}


def corrections(folder, seed, version=VERSION, annotate=None):
    meta = json.loads((folder/"manifest.json").read_text())
    if (meta["version"] != version or meta["seed"] != seed or
            meta["model"] != hashlib.sha256(source_model(seed, version).read_bytes()).hexdigest()):
        raise ValueError("纠错示范版本或来源错误")
    expected = scenarios(version)
    with (folder/"samples.tsv").open() as f:
        audit = list(csv.DictReader(f, delimiter="\t"))
    rows = meta["rows"]
    if len(rows) != len(expected) or len(audit) != len(rows):
        raise ValueError("训练清单不完整")
    sections, bands = [], []
    for start in range(0, len(rows), meta["jobs"]):
        xs = np.load(folder/f"x-{start}.npy", mmap_mode="r")
        ys = np.load(folder/f"audit-{start}.npy", mmap_mode="r")
        for i, (x, y) in enumerate(zip(xs, ys, strict=True), start):
            r, a = rows[i], audit[i]
            if dict(id=r["id"], spec=r["spec"]) != expected[i] or a["id"] != r["id"]:
                raise ValueError("纠错工况与新种子清单不符")
            n = r["metrics"]["decisions"]
            if digest(x[:n]) != a["states"] or digest(y[:n]) != a["labels"]:
                raise ValueError("纠错输入或标签校验失败")
            labels = fields(y[:n], meta["schema"])
            data, tail, counts = training_rows(x[:n], labels, r["metrics"])
            if any(r[k] != v for k, v in counts.items()):
                raise ValueError("纠错标签掩码不一致")
            if annotate:
                annotate(x[:n, :bc.INPUTS], labels)
            sections.append(data)
            bands.append(tail)
    if len(sections) != len(expected):
        raise ValueError("缺失纠错局")
    return np.concatenate(sections), np.concatenate(bands)


def train(data, source, dest, seed):
    if source is None:
        # Pure BC control. Same new commands and terrain, driven by the 200 Hz teacher.
        variants = {"expert": WEIGHTS["equal"]}
    else:
        variants = WEIGHTS
        rows, tail = corrections(source/str(seed), seed)
    for name, factors in variants.items():
        folder = dest/f"{name}-{seed}"
        args = bc.parser().parse_args(["--data", str(data), "--hz", "200", "--out", str(folder),
                                       "--recovery", "--seed", str(seed), "--every", "15"])
        if name == "expert":
            specs, extra = bc.data(args, VERSION)
            if specs != scenarios():
                raise ValueError("专家对照与纠错工况不同")
            rows = extra.cpu().numpy()
            tail = np.full(len(rows), 3, dtype=np.int8)
            del extra
        args.dagger = dict(source=str(source) if source else "expert", version=VERSION, weights=factors)
        folder.mkdir(parents=True)
        bc.fit(args, (rows, np.asarray(factors, dtype="f")[tail]))
        result = json.loads((folder/"curve.jsonl").read_text().splitlines()[-1])
        if result["updates"] != 17940 or result["total_draws"] != 60*611768:
            raise RuntimeError("训练预算与 E2 不一致")
        if name == "equal":
            draws = result["extra_draws"]
        elif name == "taper" and result["extra_draws"] != draws:
            raise RuntimeError("两组示范采样数量不同")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, required=True)
    group = ap.add_mutually_exclusive_group(required=True)
    group.add_argument("--source", type=Path)
    group.add_argument("--expert", action="store_true", help="新工况仍由教师驾驶，作为等预算对照")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seed", type=int, choices=SEEDS)
    args = ap.parse_args()
    if not new_run_target(args.out):
        ap.error("需要 run/ 下的新目录")
    for seed in ([args.seed] if args.seed else SEEDS):
        train(args.data, args.source, args.out, seed)
