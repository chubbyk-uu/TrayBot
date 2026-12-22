"""构造新的开发工况。先排除旧种子、完全相同和镜像工况，再运行。"""

import gzip, json
from pathlib import Path
import sys
import numpy as np
from bc_data import check_split
from e6_blind import key
from e6 import REF, check
from v5 import manifest
from v5_pool import pool
from v5_train import SEEDS, BUDGET


def dev():
    rows = pool(76000000, 72)
    for i in range(24):
        seed = 76100000 + i
        r = np.random.default_rng(seed)
        s = dict(kind="flat", speed=r.uniform(0.9, 1.7), seed=seed)
        family = ["regular", "route", "slope", "pit"][i // 6]
        if family == "regular":
            if i < 4:
                s.update(yaw=(-1) ** i * 0.55, maneuver="turn" if i < 2 else "slalom")
            else:
                s.update(maneuver="brake")
        elif family == "route":
            s.update(kind="route", mm=r.uniform(5, 14), grade=r.uniform(5, 13), length=5.0)
        elif family == "slope":
            s.update(kind="downhill" if i % 2 else "uphill", grade=r.uniform(8, 18))
        else:
            s.update(kind="pit", mm=r.uniform(20, 45), length=0.28, side="right" if i % 2 else "left")
        rows.append(dict(id=f"{family}/{seed}", spec=s))
    return rows


def audit(out):
    out.mkdir()
    seeds = set()
    configs = set()
    for f in REF.glob("*/*.jsonl*"):
        if f.parent.name == "rl-v5":
            continue
        with (gzip.open if f.suffix == ".gz" else open)(f, "rt") as stream:
            for line in stream:
                s = json.loads(line)
                if isinstance(s, dict) and "seed" in s.get("spec", {}):
                    seeds.add(s["spec"]["seed"])
                    configs.add(key(s["spec"]))
    groups = [pool(72000000, 480), pool(73000000, 144)] + [pool(k, BUDGET * 12) for k in SEEDS] + [dev()]
    prior = len(seeds)
    all_cases = sum(groups, [])
    check_split(all_cases)
    for c in all_cases:
        s = c["spec"]
        k = key(s)
        check(s["seed"] not in seeds and k not in configs and round(s["speed"], 5) != s["speed"], c)
        seeds.add(s["seed"])
        configs.add(k)
    check(len(seeds) == prior + len(all_cases), "重复种子")
    manifest(out / "dev.jsonl", groups[-1])
    print(prior, len(all_cases), len(groups[-1]), "disjoint")


if __name__ == "__main__":
    audit(Path(sys.argv[1]))
