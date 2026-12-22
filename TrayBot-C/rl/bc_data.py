"""E2 按整局生成新工况，采集动作前的学生输入和限幅后教师标签。"""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import random

import numpy as np

from e0 import ROOT, load_plan, native, new_run_target, rollout

VERSION = "bc-1"
STATUS = ("off", "waiting", "solved", "missing", "timeout", "infeasible", "invalid", "stale")
SEEDS = {"pilot": 1240000, "train": 1250000, "valid": 1260000, "dagger1": 1270000,
         "dagger2": 1280000, "stand2": 1290000, "dagger3": 1300000,
         "value": 1310000, "valuecheck": 1320000, "ppo": 1330000,
         "bvalue": 1510000, "bcheck": 1520000, "btrain": 1570000, "bextra": 1560000}
KINDS = ("straight", "turn", "turn", "brake", "slalom", "straight", "turn", "slalom",
         "step", "groove", "pit", "step", "groove", "pit", "uphill", "downhill",
         "rough", "route", "wave", "route", "push", "push", "turn", "straight")


def case(split, i):
    seed = SEEDS[split]+i
    rng = random.Random(seed)
    j = i % len(KINDS)
    kind = KINDS[j]
    def draw(a, b):
        return round(rng.uniform(a, b), 5)
    if split == "stand2":
        # The flat road requires a positive design speed. The stand fixture commands zero.
        spec = dict(kind="flat", speed=1.2, seed=seed, height=rng.randrange(670, 1031, 10),
                    mode=rng.choice(("fixed_mass", "linear_density")),
                    latency_ms=draw(5., 13.), jitter_us=rng.randint(200, 2500))
        return dict(id=f"{split}/{i:04}", spec=spec)
    spec = dict(kind="flat", speed=draw(.55, 1.15) if j < 3 else draw(.85, 2.55), seed=seed)
    if kind in ("turn", "brake", "slalom"):
        spec["maneuver"] = kind
        if kind != "brake":
            spec["yaw"] = (-1 if j == 1 or (j != 2 and rng.random() < .5) else 1)*draw(.18, .6)
    elif kind == "push":
        axis = "x" if j == 20 else "y"
        spec["challenge"] = {f"push_{axis}_Ns": rng.choice([-1, 1])*draw(.25, 3.2)}
    elif kind != "straight":
        spec.update(kind=kind, speed=draw(.9, 1.93))
        spec["start"] = round(spec["speed"]*draw(1.65, 2.3), 4)
        if kind in ("step", "groove", "pit"):
            spec.update(mm=draw(6, 24 if kind == "step" else 38), length=draw(.17, .38),
                        side="both" if j < 11 else rng.choice(("left", "right")),
                        sharp=kind != "pit" and rng.random() < .55)
        if kind in ("uphill", "downhill", "route"):
            spec["grade"] = draw(4, 16)
        if kind in ("route", "rough"):
            spec.update(mm=draw(5, 18), length=draw(4.2, 5.3))
        if kind == "wave":
            spec.update(mm=draw(10, 39), length=draw(1.2, 2.))
    if j >= 8 and j not in (20, 21):
        if j == 22 or rng.random() < .25:
            spec.update(height=rng.randrange(670, 1031, 10), mode=rng.choice(["fixed_mass", "linear_density"]))
        if j == 23 or rng.random() < .3:
            spec["challenge"] = dict(payload_kg=draw(.2, 2.5), wheel_mu=draw(.42, 1.12), ball_mu=draw(.4, 1.1))
        if j == 16 or rng.random() < .35:
            spec.update(lag_ms=draw(.3, 3.5), latency_ms=draw(5., 13.), jitter_us=rng.randint(200, 2500),
                        drop=draw(.01, .08))
    return dict(id=f"{split}/{i:04}", spec=spec)


def plan(split, blocks):
    if not 1 <= blocks <= 400:
        raise ValueError("invalid split size")
    ids = [0, 1, 2, 3, 11, 16] if split == "pilot" else range(len(KINDS)*blocks)
    return [case(split, i) for i in ids]


def check_split(cases):
    known = load_plan()
    for name in ("course-v1", "rl-v3d"):
        known += list(map(json.loads, (ROOT/f"reference/{name}/plan.jsonl").read_text().splitlines()))
    known += json.loads((ROOT/"reference/rl-e1/checks.json").read_text())["cases"]
    def key(c):
        s = dict(c["spec"])
        s.pop("seed")
        if s.get("side") == "right":
            s["side"] = "left"
        if "yaw" in s:
            s["yaw"] = abs(s["yaw"])
        return json.dumps(s, sort_keys=True)
    seeds = {c["spec"]["seed"] for c in known} | {920099, 940001, 940002}
    with (ROOT/"reference/rl-v3d/test.tsv").open() as f:
        seeds.update(int(r["seed"]) for r in csv.DictReader(f, delimiter="\t"))
    inputs = {key(c) for c in known}
    for c in cases:
        s = c["spec"]["seed"]
        if s in seeds or key(c) in inputs:
            raise ValueError(f"工况重复 {c['id']}")
        seeds.add(s)
        inputs.add(key(c))


def capture(cases, jobs, hz):
    args = json.dumps([c["spec"] for c in cases], allow_nan=False)
    raw, x, audit, schema = native.demonstrate(str(ROOT), args, jobs, hz)
    return json.loads(raw), x, audit, json.loads(schema)


def fields(a, schema):
    return {k: a[:, lo] if hi-lo == 1 else a[:, lo:hi] for k, (lo, hi) in schema.items()}


def masks(f):
    protected = (f["guarded"] + f["limited_mode"] + f["degraded"]) > 0
    recovery = f["recovery"].any(1)
    reliable = ((f["status"] == STATUS.index("solved")) & (f["blend"] == 1) &
                (f["submitted"] == 1) & ~protected)
    return reliable & ~recovery, reliable & recovery, protected


def validate(x, a, schema, hz, row):
    if not row["valid"] or not np.isfinite(x).all() or not np.isfinite(a).all():
        raise ValueError("无效示范")
    f = fields(a, schema)
    t = np.arange(len(x))*(1000000//(hz or 500))
    np.testing.assert_array_equal(f["t"], t)
    np.testing.assert_array_equal(f["source"], t//2000*2000)
    np.testing.assert_array_equal(f["next_t"], np.r_[t[1:], round(row["duration_s"]*1e6)])
    for key in ("body", "tray", "wheels", "gimbal", "x", "y"):
        stamp, arrival, used = f[key].T
        if ((used > 0) & ((stamp > arrival) | (arrival > t))).any():
            raise ValueError("提前使用传感器")
    solved = f["status"] == 2
    np.testing.assert_array_equal(f["mpc_source"][solved]+10000, t[solved]//10000*10000)
    if (np.abs(f["limited"]) > [8, 8, 4, 4]).any():
        raise ValueError("力矩越界")
    base, recover, protected = masks(f)
    return dict(status=dict(Counter(STATUS[int(s)] for s in f["status"])), protected=int(protected.sum()),
                base=int(base.sum()), recovery=int(recover.sum()), decisions=len(x))


def verify(cases, jobs, hz):
    from benchmark_student import KEYS, replay
    from student import SIZE
    rows, x, a, schema = capture(cases, jobs, hz)
    ref, logs, cols = rollout(cases, jobs, hz, bool(hz))
    period = 1000//(hz or 500)
    for r, y, data, log in zip(rows, x, a, logs, strict=True):
        if r["end"] != "time":
            raise ValueError("短测未跑完")
        validate(y, data, schema, hz, r)
        f = fields(data, schema)
        for k in ("previous", "request", "limited", "applied", "body", "wheels", "tray", "gimbal"):
            np.testing.assert_array_equal(f[k], log[::period, cols[k]])
        for key in ("qpos", "qvel"):
            np.testing.assert_array_equal(f["next_"+key], log[period-1::period, cols[key]])
    tape = np.ascontiguousarray(logs[:, :, cols["request"]])
    expected = [[r[k] for k in KEYS] for r in ref]
    shadow, _ = replay(cases, tape, expected, jobs, hz or 500, np.zeros(SIZE, "f"))
    np.testing.assert_array_equal(shadow[:, :, :-4], x)
    def count_change(first, second):
        return int(np.any(a[:, :, slice(*schema[first])] != a[:, :, slice(*schema[second])], axis=-1).sum())
    return dict(hz=hz, cases=len(cases), decisions=int(np.prod(x.shape[:2])),
                clipped=count_change("request", "limited"),
                lagged=count_change("limited", "applied"),
                sha256=hashlib.sha256(x.data).hexdigest())


def collect(cases, out, jobs, hz):
    out.mkdir()
    stats = []
    for i in range(0, len(cases), jobs):
        part = cases[i:i+jobs]
        rows, x, audit, schema = capture(part, jobs, hz)
        for c, r, y, a in zip(part, rows, x, audit, strict=True):
            n = r["decisions"]
            stats.append(dict(**c, metrics=r, labels=validate(y[:n], a[:n], schema, hz, r)))
        np.save(out/f"x-{i}.npy", x)
        np.save(out/f"audit-{i}.npy", audit)
    info = dict(version=VERSION, hz=hz, jobs=jobs, schema=schema, rows=stats)
    (out/"manifest.json").write_text(json.dumps(info, allow_nan=False)+"\n")
    print(out.name, len(cases), sum(r["metrics"]["pass"] for r in stats), "passed",
          sum(r["labels"]["base"] for r in stats), "clean", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=24)
    ap.add_argument("--blocks", type=int, default=8)
    ap.add_argument("--pilot", action="store_true")
    args = ap.parse_args()
    if not new_run_target(args.out) or not 1 <= args.jobs <= 48:
        ap.error("需要 run/ 下的新目录和 1～48 个线程")
    args.out.mkdir(parents=True)
    groups = {"train": plan("train", args.blocks), "valid": plan("valid", 1)}
    pilots = plan("pilot", 1)
    check_split(pilots+groups["train"]+groups["valid"])
    if args.pilot:
        checks = [verify(pilots, args.jobs, hz) for hz in (0, 250, 200)]
        (args.out/"pilot.json").write_text(json.dumps(checks, indent=2)+"\n")
        print(checks)
    else:
        for hz in (250, 200):
            for name, cases in groups.items():
                collect(cases, args.out/f"{name}-{hz}", args.jobs, hz)
