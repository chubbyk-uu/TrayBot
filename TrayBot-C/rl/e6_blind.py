"""只用工况模板生成新分层样本，冻结时不启动仿真。"""

import argparse
from collections import Counter, defaultdict
import gzip
import json
from pathlib import Path
import random

from batch_c import curriculum
from bc_data import check_split
from e6 import REF, ROOT, MODELS, check, digest, normalize, public, weights
from course_cases import fingerprint

RNG_SEED = 60000000
FOLDER = REF / "rl-e6"
BOUNDARY = dict(slope=4, step=6, groove=6, pit=4, rough=4, push=4, grip=4)


def generate(seed=RNG_SEED):
    rng = random.Random(seed)
    groups = defaultdict(list)
    for c in public():
        tier, family, _ = c["id"].split("/")
        groups[tier, family].append(c["spec"])
    plan = []
    for (tier, family), group in groups.items():
        n = BOUNDARY[family] if tier == "boundary" else 8

        # Cover both directions, the three wheel paths and every motion type.
        def stratum(s):
            return (
                s["kind"],
                s.get("side"),
                s.get("maneuver"),
                s.get("yaw", 0) > 0,
                tuple(sorted(s.get("challenge", {}))),
                s.get("mode"),
            )

        pools = defaultdict(list)
        for s in group:
            pools[stratum(s)].append(s)
        chosen = []
        while len(chosen) < n:
            keys = [k for k, p in pools.items() if p]
            rng.shuffle(keys)
            for k in keys[: n - len(chosen)]:
                candidates = pools[k]
                chosen.append(candidates.pop(rng.randrange(len(candidates))))
        for j, base in enumerate(chosen, 1):
            v = base["speed"]
            # Stay in the same acceleration profile as the template.
            lo = max(0.6 if v >= 0.6 else 0.2, v * 0.93, 1.200001 if v > 1.2 else 0.2)
            hi = min(v * 1.07, 3.0 if v > 1.2 else 1.2)
            speed = round(rng.uniform(lo, hi), 7)
            while speed == round(speed, 5):
                speed = round(rng.uniform(lo, hi), 7)
            s = dict(base, speed=speed, seed=seed + 1 + len(plan))
            if s["kind"] != "flat":
                s["start"] = round(speed * rng.uniform(1.80, 2.20), 5)
            plan.append(dict(id=f"{tier}/{family}/{j:02}", spec=s))
    return plan


def key(spec):
    s = spec.copy()
    s.pop("seed", None)
    if s.get("side") == "right":
        s["side"] = "left"
    if "yaw" in s:
        s["yaw"] = abs(s["yaw"])
    if "challenge" in s:
        s["challenge"] = {k: abs(v) for k, v in s["challenge"].items()}
    return tuple(
        (k, json.dumps(v, sort_keys=True) if isinstance(v, dict) else v) for k, v in sorted(s.items())
    )


def audit(plan):
    counts = Counter(c["id"].split("/")[0] for c in plan)
    check(counts == dict(regular=104, challenge=104, boundary=32), counts)
    check_split(plan)
    seeds = set()
    specs = set()
    counts_by_file = {}

    def include(s):
        seeds.add(s["seed"])
        specs.add(key(s))

    for f in sorted(REF.glob("*/" + "*.jsonl*")):
        if f.parent == FOLDER:
            continue
        op = gzip.open if f.suffix == ".gz" else open
        n = 0
        with op(f, "rt") as stream:
            for line in stream:
                r = json.loads(line)
                if isinstance(r, dict) and "spec" in r and "seed" in r["spec"]:
                    include(r["spec"])
                    n += 1
        if n:
            counts_by_file[str(f.relative_to(REF))] = n
    for s in curriculum(20261223, 0, 6000, 0.9):
        include(s)
    check(set(range(1320240, 1320336)) <= seeds, "E4 追加样本未纳入")
    fresh = set()
    for c in plan:
        s = normalize(c)
        # Non-grid speeds separate these inputs even from unarchived V3/V4 draws
        # rounded to five decimals. Verify rather than relying on the seed alone.
        check(s["seed"] > 59999999 and s["seed"] not in seeds and round(s["speed"], 5) != s["speed"], c)
        k = key(s)
        check(k not in specs and k not in fresh, c)
        fresh.add(k)
    check(len({c["spec"]["speed"] for c in plan}) == 240, "重复速度")
    for a in MODELS:
        weights(a)
    files = [
        ROOT / f
        for f in (
            "traybot.json",
            "boxes_mm.json",
            "hardware.json",
            "src/eval.cpp",
            "rl/e6.hpp",
            "rl/e6.py",
            "rl/e6_run.py",
            "rl/e6_report.py",
            "rl/e6_blind.py",
        )
    ]
    files.extend(REF / f for f in MODELS.values())
    return dict(
        seed=RNG_SEED,
        counts=counts,
        manifest=fingerprint(plan),
        archived=counts_by_file,
        v3c2=6000,
        prior_unique=len(specs),
        prior_seeds=len(seeds),
        overlap=0,
        hashes={str(f.relative_to(ROOT)): digest(f) for f in files},
    )


def frozen():
    plan = list(map(json.loads, (FOLDER / "blind.jsonl").read_text().splitlines()))
    check(
        plan == generate() and audit(plan) == json.loads((FOLDER / "freeze.json").read_text()),
        "留出清单或冻结输入已变",
    )
    return plan


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    folder = parser.parse_args().out
    plan = generate()
    report = audit(plan)
    folder.mkdir()
    (folder / "blind.jsonl").write_text("".join(json.dumps(c, sort_keys=True) + "\n" for c in plan))
    (folder / "freeze.json").write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(report["manifest"], report["prior_unique"], report["counts"])
