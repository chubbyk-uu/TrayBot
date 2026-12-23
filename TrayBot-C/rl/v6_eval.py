"""先冻结，再跑分。保留逐场评分、共同窗口、失败前一秒及手柄回放。"""

from concurrent.futures import ThreadPoolExecutor
import gzip
import json
import os
import sys
from pathlib import Path
import numpy as np
from e6 import ROOT, REF, batch, read, write, check, digest, public
from e6_report import window, match, ROAD
from e6_run import standard
from e6_special import fixtures
from e6_blind import audit, generate, key, fingerprint
from v41_unseen import scan
from v6 import run, batches
from v5 import manifest
from v6_pool import cases
from v6_train import SEEDS, BUDGET

SEED = 107000000


def seal(folder):
    info = folder / "freeze"
    plan = generate(SEED)
    meta = audit(plan)
    seeds, keys, hashes = set(), set(), set()
    scan(json.loads((REF / "rl-v41-dual/seal.json").read_text()), seeds, keys, hashes)
    for path in REF.rglob("*.jsonl*"):
        if path.parent.name == "rl-v6" and path.name == "blind.jsonl":
            continue
        with (gzip.open if path.suffix == ".gz" else open)(path, "rt") as f:
            for line in f:
                scan(json.loads(line), seeds, keys, hashes)
    for start, n in [(101000000, 144), (102000000, 48), *((s, BUDGET * 12) for s in SEEDS)]:
        scan(cases(start, n), seeds, keys, hashes)
    check(set(range(93000001, 93000241)) <= seeds, "未包含上次留出")
    for c in plan:
        s = c["spec"]
        check(s["seed"] not in seeds and key(s) not in keys, c)
    meta.update(
        seed=SEED, checked_seeds=len(seeds), checked_specs=len(keys), actors=digest(info / "frozen.tsv")
    )
    for name in ["rl/outer.hpp", "rl/outer.cpp", "src/mpc.cpp", "src/control.cpp", "rl/v6_eval.py"]:
        meta["hashes"][name] = digest(ROOT / name)
    manifest(info / "blind.jsonl", plan)
    (info / "seal.json").open("x").write(json.dumps(meta, indent=2, sort_keys=True) + "\n")
    print(meta["counts"], meta["checked_specs"])


def models(info):
    yield "mpc21", 100, None
    for r in read(info / "frozen.tsv"):
        file = info / r["file"]
        check(digest(file) == r["sha256"], file)
        yield r["arm"], 100 if r["arm"].endswith("100") else 50, np.load(file)


def road(folder, suite):
    info = folder / "freeze"
    half = suite == "half"
    if suite == "blind":
        plan = list(map(json.loads, (info / "blind.jsonl").read_text().splitlines()))
        meta = json.loads((info / "seal.json").read_text())
        check(plan == generate(SEED) and fingerprint(plan) == meta["manifest"], "留出已变")
        check(meta["actors"] == digest(info / "frozen.tsv"), "模型已变")
        for name, sha in meta["hashes"].items():
            check(digest(ROOT / name) == sha, name)
    elif suite == "public":
        plan = public()
    elif suite == "special":
        plan = fixtures()
    elif half:
        changed = {r["id"] for r in read(folder / "public/full.tsv") if int(r["vs_mpc"])}
        plan = [c for c in public() if c["id"] in changed or standard(c)]
    else:
        raise ValueError(suite)
    out = folder / suite
    out.mkdir()
    manifest(out / "plan.jsonl", plan)
    arms = list(models(info))
    full, shared = [], []
    impacts = []
    for part in batches(plan):
        group = [dict(c, spec=dict(c["spec"], half=half)) for c in part]
        data = {}
        for arm, hz, weights in arms:
            if weights is None:
                rows, trace, _ = batch(group, arm)
            else:
                b = run(group, hz, weights, record=True)
                rows, trace = b.rows, b.trace[:, :, :22].copy()
                del b
            data[arm] = (rows, trace)
        for i, c in enumerate(part):
            scores = {k: rs[i] for k, (rs, _) in data.items()}
            n = min(r["counts"]["physics"] for r in scores.values())
            for arm, r in scores.items():
                x = data[arm][1][i, : r["counts"]["physics"]]
                r["arm"] = arm
                base = dict(
                    id=c["id"],
                    arm=arm,
                    half=half,
                    passed=r["pass"],
                    end=r["end"],
                    issues=r.get("issues", ""),
                    complete=all(v["end"] == "time" for v in scores.values()),
                    unanimous=all(v["pass"] for v in scores.values()),
                    vs_mpc=int(r["pass"]) - int(scores["mpc21"]["pass"]),
                )
                w = window(r, x, 1 + half)
                match(r, w)
                impacts.append(dict(id=r["id"], arm=arm, **{k: r.get("road", {}).get(k) for k in ROAD}))
                full.append(dict(base, **w))
                shared.append(dict(base, **(window(r, x[:n], 1 + half) if n < len(x) else w)))
                if r["end"] != "time":
                    np.savez_compressed(
                        out / f"{arm}-{c['id'].replace('/', '_')}.npz",
                        trace=x[-1000 * (1 + half) :: 1 + half].astype("f"),
                    )
    write(out / "impact.tsv", impacts)
    write(out / "full.tsv", full)
    write(out / "shared.tsv", shared)
    print(suite, len(full), sum(r["passed"] for r in full))


def manual(folder):
    from manual import commands, frozen
    from v41_drives import stick, sequence
    from manual import run as drive, measure, fingerprint as command_hash
    from v41_idle import measure as rest

    def one(job):
        out, c, cmd, h, (a, policy, w) = job
        m, x, _ = drive(c, (policy, w), h, cmd, enhanced=True)
        r = measure(c, a, h, m, x, cmd)
        windows = []
        if m["end"] == "time":
            times = range(18000, 50001, 16000) if c["id"].startswith("restart") else [len(x)]
            for t in times:
                for n in (4000, 24000):
                    if t >= n and not np.any(x[t - n : t, 8:10]):
                        windows.append(dict(case=c["id"], arm=a, half=h, t=t, n=n, **rest(x[t - n : t])))
        if c["id"] == "idle-0":
            r.update(
                signed=x[:, 6].mean(),
                absolute=abs(x[:, 6]).mean(),
                **{
                    f"dx{k}": v
                    for k, v in enumerate(np.diff(x[np.arange(0, 128001, 16000).clip(max=len(x) - 1), 10]))
                },
            )
        if c["id"] in ("pad", "idle-0") or r["end"] != "time":
            np.savez_compressed(
                out / f"{c['id']}-{a}-{int(h)}.npz", x=(x if r["end"] == "time" else x[-2000:]).astype("f")
            )
        return r, windows

    out = folder / "manual"
    out.mkdir()
    plan = [(c, commands(c)) for c in frozen()]
    plan.append((dict(id="pad", seed=0, arena=True, sport=False), stick()))
    for c in json.loads((REF / "rl-v41-dual/seal.json").read_text())["drives"]:
        if c["id"].startswith("restart"):
            cmd = sequence(c["seed"], c["sport"])
            check(command_hash(cmd) == c["sha256"], c)
            plan.append((c, cmd))
    arms = [
        (a, "outer" + str(hz), w) if w is not None else (a, a, np.empty(0, "f"))
        for a, hz, w in models(folder / "freeze")
    ]
    jobs = [(out, c, cmd, h, a) for h in (False, True) for c, cmd in plan for a in arms]
    with ThreadPoolExecutor(20) as pool:
        data = list(pool.map(one, jobs))
    rows = [r for r, _ in data]
    write(out / "drive.tsv", rows)
    write(out / "idle.tsv", [r for r in rows if r["case"] == "idle-0"])
    write(out / "windows.tsv", [w for _, ws in data for w in ws])
    print("manual", len(data))


def timing(folder):
    cpu = min(os.sched_getaffinity(0))
    os.sched_setaffinity(0, {cpu})
    plan = [
        dict(id=f"timing/{i}", spec=dict(seed=0, speed=1.2, **s))
        for i, s in enumerate(
            [
                dict(kind="flat", yaw=0.6),
                dict(kind="route", grade=8, mm=10, length=6),
                dict(kind="step", side="left", mm=10),
            ]
        )
    ]
    records = []
    for arm, hz, weights in models(folder / "freeze"):
        if weights is None:
            rows, _, t = batch(plan, arm, jobs=1, bench=True)
            t = t[:, :, [3, 0, 1]]
        else:
            b = run(plan, hz, weights, record=True, jobs=1)
            rows = b.rows
            t = b.trace[:, :, [84, 85, 87]]
        for phase in ("decision", "hold"):

            def slice_ticks(a, r):
                t = np.arange(1000, r["counts"]["physics"])
                return a[t[(t % (1000 // hz) == 0) == (phase == "decision")]]

            v = np.concatenate([slice_ticks(a, r) for a, r in zip(t, rows, strict=True)])
            row = dict(
                arm=arm,
                phase=phase,
                fallback=sum(r.get("mpc", {}).get("fallback", 0) for r in rows)
                if phase == "decision" and weights is None
                else None,
                timeout=sum(r.get("mpc", {}).get("status", {}).get("timeout", 0) for r in rows)
                if phase == "decision" and weights is None
                else None,
                cpu=cpu,
                decisions=len(v),
                completed=sum(r["end"] == "time" for r in rows),
                over_period=int((v[:, 2] > 1e6 / hz).sum()),
                over_motor=int((v[:, 2] > 1000).sum()),
            )
            for j, k in enumerate(("net_or_solve", "update", "control")):
                a = v[v[:, j] > 0, j]
                row[k + "_p50"], row[k + "_p99"] = np.percentile(a, [50, 99]) if len(a) else (None, None)
            records.append(row)
    write(folder / "timing.tsv", records)


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    for suite in sys.argv[2:]:
        if suite in ("manual", "timing", "seal"):
            {"manual": manual, "timing": timing, "seal": seal}[suite](folder)
        else:
            road(folder, suite)
