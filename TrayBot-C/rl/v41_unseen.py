"""V4.1 冻结清单和防泄漏检查。无需启动仿真。"""

import gzip
import json
import sys
from pathlib import Path

from e6 import REF, ROOT, check, digest, read
from e6_blind import audit, generate, key
from manual import fingerprint
from manual_check import sticks
from v41_dual import arms
from v41_restart import sequence

SEED = 93000000
FILES = [
    "traybot.json",
    "hardware.json",
    "boxes_mm.json",
    "src/experiment.cpp",
    "src/eval.cpp",
    "rl/drive.hpp",
    "rl/e6.hpp",
    "rl/student.hpp",
    "rl/manual.py",
    "rl/v41_restart.py",
    "rl/manual_check.py",
    "rl/v41_dual.py",
    "rl/v41_drives.py",
]


def scan(v, seeds, keys, hashes):
    if isinstance(v, dict):
        if isinstance(v.get("seed"), int):
            seeds.add(v["seed"])
            if "speed" in v:
                keys.add(key(v))
        if "sha256" in v:
            hashes.add(v["sha256"])
        for part in v.values():
            scan(part, seeds, keys, hashes)
    elif isinstance(v, list):
        for item in v:
            scan(item, seeds, keys, hashes)


def hashes():
    files = FILES + ["rl/e6_blind.py", "rl/v41_unseen.py"]
    for i in range(3):
        files.extend([f"reference/rl-v41/start/start-{i + 3}.npz", f"reference/rl-v41/ppo/ppo-16-{i}.npz"])
    return {f: digest(ROOT / f) for f in files}


def freeze(out):
    models = list(arms())
    plan = generate(SEED)
    info = audit(plan)
    seeds, keys, used = set(), set(), set()
    for path in REF.rglob("*.jsonl*"):
        if "rl-v41-dual" in path.parts:
            continue
        with (gzip.open if path.suffix == ".gz" else open)(path, "rt") as f:
            for line in f:
                scan(json.loads(line), seeds, keys, used)
    for pattern in ("plan.tsv", "samples-*.tsv", "cases.tsv"):
        for path in REF.rglob(pattern):
            if "rl-v41-dual" in path.parts:
                continue
            for row in read(path):
                if row.get("seed", "").isdigit():
                    seeds.add(int(row["seed"]))
                used.add(row.get("sha256"))
                used.add(row.get("source", "").split("/")[-1])
    check(set(range(60000001, 60000241)) <= seeds, "E6 留出集缺失")
    for c in plan:
        s = c["spec"]
        check(s["seed"] not in seeds and key(s) not in keys, c)
    drives = []
    for i in range(24):
        seed = SEED + 200000 + i
        style = "restart" if i < 12 else "curve"
        c = {
            "id": f"{style}-{seed}",
            "sport": bool(i % 2),
            "arena": False,
            "seed": seed,
            "seconds": 50 if i < 12 else 36,
        }
        a = fingerprint(sequence(seed, c["sport"]) if i < 12 else sticks(c))
        check(seed not in seeds and a not in used, c)
        drives.append(dict(c, sha256=a))
        used.add(a)
    data = {
        "seed": SEED,
        "manifest": info["manifest"],
        "tiers": info["counts"],
        "archived_seeds": len(seeds),
        "archived_specs": len(keys),
        "overlap": 0,
        "arms": [m[0] for m in models],
        "hashes": hashes(),
        "roads": plan,
        "drives": drives,
    }
    with (out / "seal.json").open("x") as f:
        json.dump(data, f, indent=1, sort_keys=True)
    print(info["counts"], len(seeds), len(keys), len(drives), digest(out / "seal.json"))


def seal(out):
    data = json.loads((out / "seal.json").read_text())
    check(data["hashes"] == hashes() and data["arms"] == [m[0] for m in arms()], "冻结后文件或模型变化")
    check(data["roads"] == generate(SEED), "清单已变")
    return data


def frozen(out):
    return seal(out)["roads"]


def restarts(out):
    return seal(out)["drives"]


if __name__ == "__main__":
    freeze(Path(sys.argv[1]))
