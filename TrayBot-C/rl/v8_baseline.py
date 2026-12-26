"""只校对 V7.6 开发记录与组合托盘。不会调用整车验收清单加载器。"""

import csv
import gzip
import hashlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from v76tray import frozen_chassis
from v76tray_eval import TRAY, cases, evaluate

ROOT = Path("reference/rl-v76/pure")


def tray_weights():
    parts = []
    for group in ("tray-flat", "tray-split"):
        folder = ROOT / group
        path = folder / "ema.npy"
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        assert digest + "  ema.npy" in (folder / "SHA256SUMS").read_text()
        parts.append(np.load(path))
    flat, split = parts
    assert len(flat) == TRAY and len(split) == 2 * TRAY
    return flat, split, np.concatenate([flat, split[TRAY:]])


def fixed30(half):
    with gzip.open(ROOT / "tray-flat/pairs.tsv.gz", "rt") as f:
        group = [
            "road/" + r["id"]
            for r in csv.DictReader(f, delimiter="\t")
            if r["half"] == str(half) and r["shared"] == "True"
        ]
    assert len(set(group)) == len(group) == 30
    return group


def verify():
    w = frozen_chassis()
    for name in ("joint", "tray-flat", "tray-split"):
        digest = hashlib.sha256((ROOT / name / "ema.npy").read_bytes()).hexdigest()
        print(name, digest)
    for h in (False, True):
        fixed30(h)
    files = ("tray-flat/scores.tsv.gz", "tray-split/scores.tsv.gz", "accept/development.tsv.gz")
    with ThreadPoolExecutor(20) as pool:
        for tray, fn in zip(tray_weights(), files, strict=True):
            with gzip.open(ROOT / fn, "rt") as f:
                expected = {
                    (r["id"], r["half"]): r
                    for r in csv.DictReader(f, delimiter="\t")
                    if r["arm"] == "ema"
                }
            jobs = [
                (None, "ema", w, tray, h, c)
                for h in (False, True)
                for c in cases()
                if "accept" in fn or c[0].split("/")[0] in ("M3", "brake", "slalom", "road")
            ]
            n = 0
            for r in pool.map(evaluate, jobs):
                e = expected[(r["id"], str(r["half"]))]
                for k in ("passed", "end", "speed", "yaw", "stop", "rms", "peak", "seconds"):
                    assert str(r[k]) == e[k] or (r[k] is None and not e[k]), (r["id"], k, e[k], r[k])
                n += 1
            assert n == (386 if "accept" in fn else 234)
            print(fn, n, "ok")


if __name__ == "__main__":
    verify()
