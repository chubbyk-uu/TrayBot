"""E2.5 第二轮三组同序对照。按完整轨迹计算航向，过滤标签后再拼接。"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

import bc
from bc_data import masks, new_run_target
from bc_eval import table
from dagger import ROOT, SEEDS, VERSION, scenarios
from student import CHANNELS, HISTORY, native
from train_dagger import WEIGHTS, corrections
from torque_noise import AMPLITUDE, FREQUENCIES, NOISE_STD, VARIANTS, TorqueNoise

MODES = ("pool", "quiet", "heading")
SPLITS = {"correct": VERSION, "dagger2": "dagger2", "stand2": "stand2"}


def phases(x, labels):
    # Time and teacher actions classify training examples only.
    t = labels["t"]
    frame = x[:, HISTORY-CHANNELS:HISTORY]
    quiet = ((abs(frame[:, 3]*3) < .05) & (abs(frame[:, 4]*2) < .10) &
             (abs(labels["limited"][:, :2]).max(axis=1) < .05))
    return np.select([quiet & (t >= 1e6) & (t < 2e6), quiet & (t >= 15e6) & (t < 16e6)],
                     [1, 2], default=0).astype(np.int8)


def restore(groups, weight, budget):
    # Match both quiet categories while preserving total loss mass and within-category ratios.
    target = np.bincount(groups[:budget], minlength=3)/budget
    mass = np.bincount(groups, weights=weight, minlength=3)
    if not np.all(mass > 0) or not np.all(target > 0):
        raise ValueError("稳态分组不完整")
    adjusted = (weight*(target*mass.sum()/mass)[groups]).astype("f")
    np.testing.assert_allclose(np.bincount(groups, weights=adjusted), target*mass.sum(), rtol=1e-6)
    return adjusted


def verify_sources(root):
    for archive, versions in (("rl-e25c", ("correct",)), ("rl-e25e", ("dagger2", "stand2"))):
        ref = ROOT/"reference"/archive
        actual = []
        for version in versions:
            for seed in SEEDS:
                with (root/version/str(seed)/"samples.tsv").open() as f:
                    actual.extend(csv.DictReader(f, delimiter="\t"))
        with (ref/"samples.tsv").open() as f:
            if actual != list(csv.DictReader(f, delimiter="\t")):
                raise ValueError(f"{archive} 采集轨迹不一致")
        cases = [c for version in versions for c in scenarios(SPLITS[version])]
        if cases != list(map(json.loads, (ref/"cases.jsonl").read_text().splitlines())):
            raise ValueError("采集工况不一致")


def train(root, out, seed, vibration=False):
    original, extra, angles = [], [], []
    for _, x, labels in bc.chunks(root/"demos", 200, "train"):
        clean, recovery, _ = masks(labels)
        original.append(phases(x, labels)[clean | recovery])
    base = np.concatenate(original)
    budget = len(base)
    if list(np.bincount(base)[1:]) != [38400, 30664] or budget != 611768:
        raise ValueError("原始示范配比不符")

    def annotate(x, labels):
        clean, recovery, _ = masks(labels)
        take = clean | recovery
        extra.append(phases(x, labels)[take])
        angles.append(native.student_heading(np.ascontiguousarray(x), 200, True)[take])

    data, bands = zip(*(corrections(root/key/str(seed), seed, version, annotate)
                        for key, version in SPLITS.items()))
    rows = np.concatenate(data)
    del data
    groups = np.concatenate([base, *extra])
    initial = np.concatenate((np.ones(budget, dtype="f"),
                              np.asarray(WEIGHTS["taper"], "f")[np.concatenate(bands)]))
    adjusted = restore(groups, initial, budget)
    report = []
    if vibration:
        with (ROOT/"reference/rl-e25e/training.tsv").open() as f:
            ref = next(r for r in csv.DictReader(f, delimiter="\t")
                       if r["mode"] == "heading" and int(r["seed"]) == seed)
    for mode in (VARIANTS if vibration else MODES):
        folder = out/f"{mode}-{seed}"
        flags = ["--accumulate"] if mode == "heading" or vibration else []
        args = bc.parser().parse_args(["--data", str(root/"demos"), "--hz", "200", "--out", str(folder),
                                       "--recovery", "--seed", str(seed), "--every", "15", *flags])
        w = initial if mode == "pool" else adjusted
        mass = np.bincount(groups, weights=w)
        if flags and rows.shape[1] == bc.INPUTS+4:
            rows = np.column_stack((rows[:, :-4], np.concatenate(angles), rows[:, -4:]))
        args.dagger = dict(splits=SPLITS, mode=mode, weights=WEIGHTS["taper"], weighted_mass=mass.tolist())
        perturb = None
        if vibration:
            perturb = TorqueNoise(mode, seed, "cuda")
            args.dagger.update(sigma=NOISE_STD if perturb.noise else 0,
                               amplitude=AMPLITUDE if perturb.penalty else 0, frequencies=FREQUENCIES)
        folder.mkdir(parents=True)
        bc.fit(args, (rows, w[budget:]), original_weights=w[:budget], perturb=perturb)
        end = json.loads((folder/"curve.jsonl").read_text().splitlines()[-1])
        if end["updates"] != 17940 or end["total_draws"] != 60*budget:
            raise RuntimeError("梯度预算发生变化")
        if report and report[0]["order_sha256"] != end["order_sha256"]:
            raise RuntimeError("三组抽样顺序不一致")
        if vibration and end["order_sha256"] != ref["order_sha256"]:
            raise RuntimeError("抗振训练与原 C 组抽样顺序不一致")
        report.append(dict(mode=mode, seed=seed, pool=len(w), idle=mass[1]/mass.sum(), stop=mass[2]/mass.sum(),
                           loss=end["loss"], updates=end["updates"], draws=end["total_draws"],
                           extra_draws=end["extra_draws"], order_sha256=end["order_sha256"]))
    return report


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--vibration", action="store_true", help="复用航向组输入和配比做抗振对照")
    args = ap.parse_args()
    if not new_run_target(args.out):
        ap.error("需要 run/ 下的新目录")
    verify_sources(args.run)
    table_path = args.out/"training.tsv"
    table(table_path, [r for seed in SEEDS for r in train(args.run, args.out, seed, args.vibration)])
