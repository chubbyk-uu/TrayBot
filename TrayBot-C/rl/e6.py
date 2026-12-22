"""E6 冻结模型和同场入口。先对原生 CLI、旧表与开发轨迹做交叉校验。"""

import argparse
import csv
import hashlib
import json
from functools import cache
from pathlib import Path

import numpy as np
from e0 import ROOT, load_plan, native
from course import FLAGS, FIELDS
from course_cases import fingerprint
from roads import problems

REF = ROOT / "reference"
PUB = REF / "course-v1"
MAIN = ("classical", "mpc", "mpc21", "gate", "dagger", "ppo")
EXTRA = ("clip200", "bc", "seed1", "seed3")
MODELS = {
    "bc": "rl-e2/bc200.npz",
    "ppo": "rl-e4b/medium/ppo-0400.npz",
    "gate": "rl-v3c2/B-0250.npz",
    **{a: f"rl-e25g/bounded-124900{i}.npz" for i, a in enumerate(("seed1", "dagger", "seed3"), 1)},
}


def check(condition, message):
    if not condition:
        raise ValueError(message)


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f, delimiter="\t"))


def write(path, rows, fields=None):
    with path.open("x") as f:
        w = csv.DictWriter(
            f, fieldnames=fields or list(rows[0]), delimiter="\t", lineterminator="\n", extrasaction="ignore"
        )
        w.writeheader()
        w.writerows(rows)


def digest(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


@cache
def weights(a):
    if a not in MODELS:
        return np.empty(0, np.float32)
    rel = MODELS[a]
    path = REF / rel
    if a == "bc":
        sha = next(r["sha256"] for r in read(REF / "rl-e2/summary.tsv") if r["name"] == "rec200")
    elif a == "gate":
        sha = json.loads((REF / "rl-v3d/runs.json").read_text())["gate"]["actor_sha256"]
    else:
        folder, key = rel.split("/", 1)
        sha = next(
            line.split()[0]
            for line in (REF / folder / "weights.sha256").read_text().splitlines()
            if line.split()[1] == key
        )
    check(digest(path) == sha, rel)
    with np.load(path) as m:
        if a == "gate":
            check(m["hz"] == 100 and m["trim"] and np.allclose(m["caps"], [2, 2, 0.03, 0.03]), rel)
        else:
            check(m["hz"] == 200 and m["ema"], rel)
        return m["weights"]


def normalize(case):
    s = case["spec"].copy()
    if "height_mm" in s:
        check("height" not in s, "重复高度")
        s["height"] = s.pop("height_mm")
    unknown = s.keys() - FLAGS.keys() - {"sharp", "jitter_us", "challenge", "half", "test"}
    unknown |= s.get("challenge", {}).keys() - {"payload_kg", "push_x_Ns", "push_y_Ns", "wheel_mu", "ball_mu"}
    check(not unknown, (case["id"], unknown))
    return s


def public():
    plan = list(map(json.loads, (PUB / "plan.jsonl").read_text().splitlines()))
    check(
        len(plan) == 352
        and fingerprint(plan) == json.loads((PUB / "runs.json").read_text())["mpc21"]["manifest"],
        "公开清单已变",
    )
    return plan


def batch(plan, a, jobs=24, repeats=1, bench=False):
    specs = [normalize(c) for c in plan]
    check(len({s.get("half", False) for s in specs}) == 1 and a in MAIN + EXTRA, "批次配置错误")
    arm = "student" if a in MODELS and a != "gate" else a
    raw, data, times = native.e6(
        str(ROOT), json.dumps(specs, allow_nan=False), arm, weights(a), jobs, repeats, bench
    )
    rows = json.loads(raw)
    for c, r, x in zip(plan, rows, data, strict=True):
        r.update(
            id=c["id"],
            arm=a,
            positive_J=sum(r["cost"]["positive_J"]),
            negative_J=sum(r["cost"]["negative_J"]),
        )
        check(r["valid"] and r["end"] != "numeric" and np.isfinite(x[: r["counts"]["physics"]]).all(), (a, c))
        if "road" in r:
            r.update(entry_mps=r["road"]["entry_mps"], issues="|".join(problems(r)))
            if repeats == 1:
                check(r["pass"] == (not r["issues"]), (a, c, r["issues"]))
    return rows, data, times


def replay(plan, a):
    return [r for i in range(0, len(plan), 24) for r in batch(plan[i : i + 24], a)[0]]


def preflight(out, cli):
    out.mkdir()
    for a in MODELS:
        weights(a)
    (out / "models.sha256").write_text("".join(f"{digest(REF / f)}  {f}\n" for f in MODELS.values()))
    rows = replay(public(), "mpc21")
    file = out / "mpc21.tsv"
    write(file, rows, FIELDS)
    check(file.read_bytes() == (PUB / "mpc21.tsv").read_bytes() == cli.read_bytes(), "CLI 不一致")
    summary = [dict(model="mpc21", cases=len(rows), columns=",".join(FIELDS), sha256=digest(file))]
    for a, source, key, value in [
        ("bc", "rl-e2/scores", "name", "rec200"),
        ("clip200", "rl-e25g/recovery", "model", "clip200"),
        ("dagger", "rl-e4b/test-400/scores", "model", "dagger"),
        ("ppo", "rl-e4b/test-400/scores", "model", "medium"),
    ]:
        expected = {
            r["id"]: r
            for r in read(REF / (source + ".tsv"))
            if r[key] == value and r.get("half", "False") == "False"
        }
        rows = replay(load_plan(), a)
        check(len(rows) == len(expected) == 48, a)
        for r in rows:
            old = expected[r["id"]]
            keys = [k for k in FIELDS if k in old]
            for k in keys:
                check(("" if r[k] is None else str(r[k])) == old[k], (a, r["id"], k, r[k], old[k]))
            if "passed" in old:
                check(str(r["pass"]) == old["passed"], r["id"])
        write(out / (a + ".tsv"), rows, FIELDS)
        summary.append(
            dict(model=a, cases=len(rows), columns=",".join(keys), sha256=digest(out / (a + ".tsv")))
        )
    write(out / "preflight.tsv", summary)
    print("CLI + 原表 352 场逐字节一致，4 组开发集各 48 场匹配")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--cli", type=Path, required=True)
    args = parser.parse_args()
    preflight(args.out, args.cli)
