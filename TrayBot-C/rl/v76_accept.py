"""冻结 V7.6 双分支候选和两份对照。只使用最后一批 EMA。"""
from pathlib import Path
import gzip
import json
import sys

import numpy as np
import v7_native
from e6 import ROOT, REF, check, digest, normalize, problems, public, write, batch
from e6_blind import generate, audit, key, fingerprint
from e6_report import window, match
from e6_special import fixtures
from v5 import manifest, batches
from v6_eval import models
from v6_pool import cases
from v761b_eval import roads
from v76tray import frozen_chassis
from v76pure_sample import TRAY
from v76pure_report import read

BASE = REF / "rl-v76/pure"
SEED = 1_986_000_000
PREVIOUS = (60000000, 93000000, 107000000, 126000000, 270000000)
NAME = "hybrid"


def trays():
    drive = np.load(BASE / "tray-flat/ema.npy")
    split = np.load(BASE / "tray-split/ema.npy")
    check(drive.shape == (TRAY,) and split.shape == (2*TRAY,), "托盘权重")
    check(all(a.dtype == np.float32 and np.isfinite(a).all() for a in (drive, split)), "模型")
    return {NAME: np.concatenate([drive, split[TRAY:]]), "2a": drive, "split": split}


def history(plan):
    meta = audit(plan)
    seeds, keys, speeds = set(), set(), set()

    # Older manifests contain lists (stick knots and offsets). Compare every speed
    # separately as well, so extra training metadata cannot hide a mirror match.
    def scan(v, seeds, keys, speeds):
        if isinstance(v, dict):
            if isinstance(v.get("seed"), int):
                seeds.add(v["seed"])
            if isinstance(v.get("speed"), (int, float)):
                speeds.add(abs(v["speed"]))
                spec = {k:v[k] for k in ("kind","speed","side","yaw","mode","height","mm",
                        "length","start","grade","maneuver","sharp","challenge") if k in v}
                keys.add(key(spec))
            for a in v.values():
                if isinstance(a, (dict, list)):
                    scan(a, seeds, keys, speeds)
        elif isinstance(v, list):
            for a in v:
                if isinstance(a, (dict, list)):
                    scan(a, seeds, keys, speeds)

    scan(json.loads((REF / "rl-v41-dual/seal.json").read_text()), seeds, keys, speeds)
    for path in sorted(REF.rglob("*.jsonl*")):
        if "accept" in path.parts:
            continue
        with (gzip.open if path.suffix == ".gz" else open)(path, "rt") as f:
            for line in f:
                scan(json.loads(line), seeds, keys, speeds)
    for base in (101000000, 102000000, 103000000, 103100000, 103200000):
        scan(cases(base, 384), seeds, keys, speeds)
    from v61 import plan as course
    from v61_train import SEEDS, BUDGET
    from v61_dev import DEV
    for base, count in [(121000000, 1), (122010000, 16), (122020000, 4), (122500000, 16),
                        *((s, BUDGET) for s in SEEDS)]:
        for j in range(count):
            scan(course(base + j*24), seeds, keys, speeds)
    for base, count in [(DEV, 48), (160000000, 48), (239000000, 12), (710000000, 96)]:
        scan(cases(base, count), seeds, keys, speeds)
    scan(fixtures() + public(), seeds, keys, speeds)
    for first in PREVIOUS:
        check(set(range(first+1, first+241)) <= seeds, first)
    check(set(range(710000000, 710000096)) <= seeds, "F")
    for c in plan:
        s = normalize(c)
        check(s["seed"] not in seeds and s["speed"] not in speeds and key(s) not in keys, c)
    meta.update(seed=SEED, historical_seeds=len(seeds), historical_specs=len(keys),
                historical_speeds=len(speeds), prior_holdouts=PREVIOUS, primary=NAME,
                public=fingerprint(public()), special=fingerprint(fixtures()))
    return meta


def freeze(out):
    plan = generate(SEED)
    meta = history(plan)
    frozen_chassis()
    out.mkdir()
    manifest(out / "blind.jsonl", plan)
    rows = []
    for arm, t in trays().items():
        np.save(out / arm, t)
        file = arm + ".npy"
        rows.append(dict(arm=arm, file=file, sha256=digest(out / file)))
    write(out / "frozen.tsv", rows)
    meta["actors"] = digest(out / "frozen.tsv")
    files = [BASE / name / k for name in ("joint", "tray-flat", "tray-split")
             for k in ("ema.npy", "config.json", "course.jsonl.gz")]
    files += [ROOT / name for name in (
        "rl/v76_accept.py", "rl/v7_eval.cpp", "rl/v76.hpp", "rl/v761.cpp", "rl/v73.hpp",
        "rl/v75.hpp", "rl/v7.hpp", "rl/e6_special.py", "rl/trial.hpp", "rl/manual.py",
        "src/experiment.cpp", "src/control.cpp", "src/design.cpp", "src/mpc.cpp", "src/road.cpp",
        "src/model.cpp", "reference/course-v1/plan.jsonl", "reference/rl-v41/idle/inputs.csv")]
    meta["hashes"].update({str(f.relative_to(ROOT)):digest(f) for f in files})
    (out / "seal.json").write_text(json.dumps(meta, indent=2, sort_keys=True)+"\n")
    print(meta["counts"], meta["historical_seeds"], meta["historical_specs"], meta["manifest"])


def verify(info):
    meta = json.loads((info/"seal.json").read_text())
    for rel, sha in meta["hashes"].items():
        check(digest(ROOT/rel) == sha, rel)
    check(digest(info/"frozen.tsv") == meta["actors"], "模型清单")
    check(meta["public"] == fingerprint(public()) and meta["special"] == fingerprint(fixtures()), "工况")
    expected = trays()
    for a, _, weights in models(info):
        if weights is not None:
            np.testing.assert_array_equal(expected.pop(a), weights)
    check(not expected, expected.keys())
    plan = list(map(json.loads, (info/"blind.jsonl").read_text().splitlines()))
    check(plan == generate(SEED) and fingerprint(plan) == meta["manifest"], "留出")
    return plan


def sample(group, model, bench=False):
    arm, _, tray = model
    if tray is None:
        rows, x, times = batch(group, "mpc21", jobs=1 if bench else 24, bench=bench)
        return rows, x, times[:, :, [3, 0, 1]] if bench else None
    specs = [normalize(c) for c in group]
    check(len({s.get("half", False) for s in specs}) == 1, "步长不同")
    raw, x, times = v7_native.evaluate76(str(ROOT), json.dumps(specs, allow_nan=False),
                                         frozen_chassis(), 1 if bench else 24, tray)
    rows = json.loads(raw)
    for c, r, data in zip(group, rows, x, strict=True):
        check(r["valid"] and r["end"] != "numeric" and np.isfinite(data[:r["counts"]["physics"]]).all(), c)
        r.update(id=c["id"], arm=arm, positive_J=sum(r["cost"]["positive_J"]),
                 negative_J=sum(r["cost"]["negative_J"]))
        if "road" in r:
            r.update(entry_mps=r["road"]["entry_mps"], issues="|".join(problems(r)))
            check(r["pass"] == (not r["issues"]), c)
    return rows, x, times if bench else None


def preflight(info):
    verify(info)
    for arm, path in (("2a", "tray-flat"), ("split", "tray-split")):
        prior = read(BASE / path / "scores.tsv.gz")
        expected = {(r["id"],r["half"]):r for r in prior if r["arm"]=="ema"}
        model = next(m for m in models(info) if m[0] == arm)
        for half in (False, True):
            plan = [c for c in fixtures() if c["id"].split("/")[0] in ("M3", "brake", "slalom")]
            plan += [dict(id="road/"+name, spec=s) for name, s in roads()]
            for group in batches([dict(c,spec=dict(c["spec"],half=half)) for c in plan]):
                rows, traces, _ = sample(group, model)
                for r, x in zip(rows,traces,strict=True):
                    prev = expected[r["id"], str(half)]
                    check((str(r["pass"]),r["end"]) == (prev["passed"],prev["end"]), r["id"])
                    for k, s in (("ball_rms_mm","rms"),("ball_peak_mm","peak"),("speed_mae","speed"),
                                 ("yaw_mae","yaw"),("stop_mae","stop"),("duration_s","seconds")):
                        check(r[k] == (float(prev[s]) if prev[s] else None), (r["id"], k, r[k], prev[s]))
                    match(r,window(r,x[:r["counts"]["physics"]],1+half))
            print(arm,half,len(plan),"OK",flush=True)


if __name__ == "__main__":
    {"freeze":freeze, "check":preflight}[sys.argv[1]](Path(sys.argv[2]))
