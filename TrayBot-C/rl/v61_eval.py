"""V6.1 先封存策略和留出，再用 E6 评分窗做同场对照。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import json
import os
import gzip
import shutil
import numpy as np
from e6 import REF, ROOT, check, digest, public, batch, read, write
from e6_blind import generate, audit, key, fingerprint
from e6_special import fixtures
from e6_run import standard
from e6_report import ROAD, window, match
from manual import run as drive, commands as manual_commands, frozen, measure
from v41_idle import stick, measure as rest
from v41_restart import sequence
from v41_unseen import scan
from v5 import manifest, batches
from v6 import run as legacy
from v6_eval import models
from v61 import plan, run
from v61_probe import arms
from v61_train import SEEDS, BUDGET
from v61_dev import DEV
from v6_pool import cases

BLIND = 126000000


def prepare(z, folder):
    info = folder / "freeze"
    info.mkdir(parents=True)
    weights = []
    for a, hz, w in arms():
        if w is None or a.startswith("cut"):
            continue
        file = info / (a + ".npy")
        np.save(file, w)
        weights.append(dict(arm=a, hz=hz, file=file.name, sha256=digest(file)))
    for r in read(z / "freeze/frozen.tsv"):
        source = z / "freeze" / r["file"]
        check(digest(source) == r["sha256"], source)
        shutil.copyfile(source, info / source.name)
        weights.append(r)
    write(info / "frozen.tsv", weights)
    roads = generate(BLIND)
    meta = audit(roads)
    seeds, keys, hashes = set(), set(), set()
    scan(json.loads((REF / "rl-v41-dual/seal.json").read_text()), seeds, keys, hashes)
    for path in REF.rglob("*.jsonl*"):
        if "rl-v61" in path.parts:
            continue
        with (gzip.open if path.suffix == ".gz" else open)(path, "rt") as f:
            for line in f:
                scan(json.loads(line), seeds, keys, hashes)
    for s in (101000000, 102000000, 103000000, 103100000, 103200000):
        scan(cases(s, 384), seeds, keys, hashes)
    scan(cases(DEV, 48), seeds, keys, hashes)
    for s, n in [
        (121000000, 1),
        (122010000, 16),
        (122020000, 4),
        (122500000, 16),
        *((s, BUDGET) for s in SEEDS),
    ]:
        for j in range(n):
            scan(plan(s + j * 24), seeds, keys, hashes)
    for s in (60000000, 93000000, 107000000):
        check(set(range(s + 1, s + 241)) <= seeds, s)
    for c in roads:
        s = c["spec"]
        check(s["seed"] not in seeds and key(s) not in keys, c)
    meta.update(
        seed=BLIND, checked_specs=len(keys), checked_seeds=len(seeds), actors=digest(info / "frozen.tsv")
    )
    for name in [
        "rl/outer.hpp",
        "rl/outer61.hpp",
        "rl/outer.hpp",
        "rl/outer.cpp",
        "rl/v6_eval.py",
        "rl/v6_report.py",
        "rl/v6.py",
        "rl/v61_net.py",
        "rl/v61_train.py",
        "rl/v61_reward.py",
        "rl/manual.py",
        "rl/e6_special.py",
        "rl/drive.hpp",
        "rl/sampler61.cpp",
        "rl/v61_eval.py",
        "rl/v61.py",
        "src/control.cpp",
        "src/mpc.cpp",
    ]:
        meta["hashes"][name] = digest(ROOT / name)
    manifest(info / "blind.jsonl", roads)
    (info / "seal.json").write_text(json.dumps(meta, sort_keys=True, indent=2) + "\n")
    print(len(keys), len(roads), len(weights))


def get_plan(folder, suite):
    if suite == "public":
        return public()
    if suite == "special":
        return fixtures()
    if suite == "half":
        changed = {r["id"] for r in read(folder / "public/full.tsv") if int(r["vs_mpc"])}
        return [c for c in public() if standard(c) or c["id"] in changed]
    check(suite == "blind", suite)
    info = folder / "freeze"
    meta = json.loads((info / "seal.json").read_text())
    roads = list(map(json.loads, (info / "blind.jsonl").read_text().splitlines()))
    check(roads == generate(BLIND) and fingerprint(roads) == meta["manifest"], "留出不符")
    check(digest(info / "frozen.tsv") == meta["actors"], "模型摘要不符")
    for name, sha in meta["hashes"].items():
        check(digest(ROOT / name) == sha, name)
    return roads


def sample(group, model, bench=False):
    a, hz, w = model
    if w is None:
        rows, x, t = batch(group, a, jobs=1 if bench else 24, bench=bench)
        return rows, x, t[:, :, [3, 0, 1]] if bench else None
    new = a.startswith("rl")
    b = (run if new else legacy)(group, hz, w, record=True, jobs=1 if bench else 24)
    return (
        b.rows,
        b.trace[:, :, :22].copy(),
        b.trace[:, :, [27, 28, 29] if new else [84, 85, 87]] if bench else None,
    )


def road(folder, suite, roads):
    out = folder / suite
    out.mkdir()
    manifest(out / "plan.jsonl", roads)
    half = suite == "half"
    policies = list(models(folder / "freeze"))
    full, shared, impact = [], [], []
    for group in batches(roads):
        tests = [dict(c, spec=dict(c["spec"], half=half)) for c in group]
        data = {m[0]: sample(tests, m) for m in policies}
        for i, c in enumerate(group):
            scores = {a: rs[i] for a, (rs, _, _) in data.items()}
            n = min(r["counts"]["physics"] for r in scores.values())
            for a, r in scores.items():
                x = data[a][1][i, : r["counts"]["physics"]]
                r["arm"] = a
                base = dict(
                    id=c["id"],
                    arm=a,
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
                full.append(dict(base, **w))
                shared.append(dict(base, **(window(r, x[:n], 1 + half) if len(x) > n else w)))
                impact.append(dict(id=r["id"], arm=a, **{k: r.get("road", {}).get(k) for k in ROAD}))
                if r["end"] != "time":
                    np.savez_compressed(
                        out / f"{a}-{c['id'].replace('/', '_')}.npz",
                        trace=x[-1000 * (1 + half) :: 1 + half].astype("f"),
                    )
        del data
    for name, table in [("full", full), ("shared", shared), ("impact", impact)]:
        write(out / (name + ".tsv"), table)
    print(suite, len(full))


def manual(folder):
    out = folder / "manual"
    out.mkdir()
    paths = [(c, manual_commands(c)) for c in frozen()]
    paths.append((dict(id="pad", arena=True, sport=False, seed=0), stick()))
    for c in json.loads((REF / "rl-v41-dual/seal.json").read_text())["drives"]:
        if c["id"].startswith("restart"):
            paths.append((c, sequence(c["seed"], c["sport"])))

    def one(job):
        c, cmd, h, (a, hz, w) = job
        driver = "v61-" if a.startswith("rl") else "outer"
        policy = (driver + str(hz), w) if w is not None else (a, np.empty(0, "f"))
        m, x, _ = drive(c, policy, h, cmd, enhanced=True)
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
        if c["id"] in ("pad", "idle-0") or m["end"] != "time":
            np.savez_compressed(
                out / f"{c['id']}-{a}-{int(h)}.npz", x=(x if m["end"] == "time" else x[-2000:]).astype("f")
            )
        return r, windows

    policies = list(models(folder / "freeze"))
    with ThreadPoolExecutor(20) as ex:
        results = list(
            ex.map(one, [(c, cmd, h, a) for h in (False, True) for c, cmd in paths for a in policies])
        )
    rows = [r for r, _ in results]
    write(out / "drive.tsv", rows)
    write(out / "idle.tsv", [r for r in rows if r["case"] == "idle-0"])
    write(out / "windows.tsv", [w for _, ws in results for w in ws])
    print(len(rows))


def timing(folder):
    cpu = min(os.sched_getaffinity(0))
    os.sched_setaffinity(0, {cpu})
    group = [
        dict(id=f"timing/{i}", spec=dict(seed=0, speed=1.2, **s))
        for i, s in enumerate(
            [
                dict(kind="flat", yaw=0.6),
                dict(kind="route", grade=8, mm=10, length=6),
                dict(kind="step", side="left", mm=10),
            ]
        )
    ]
    results = []
    for m in models(folder / "freeze"):
        a, hz, _ = m
        rows, _, t = sample(group, m, True)
        check(all(r["end"] == "time" for r in rows), a)
        ticks = np.arange(1000, 16000)
        for phase in ("decision", "hold"):
            v = t[:, ticks[(ticks % (1000 // hz) == 0) == (phase == "decision")]].reshape(-1, 3)
            row = dict(
                arm=a,
                phase=phase,
                cpu=cpu,
                n=len(v),
                over_motor=int((v[:, 2] > 1000).sum()),
                over_period=int((v[:, 2] > 1e6 / hz).sum()),
                fallback=sum(r.get("mpc", {}).get("fallback", 0) for r in rows) if a == "mpc21" else None,
                timeout=sum(r.get("mpc", {}).get("status", {}).get("timeout", 0) for r in rows)
                if a == "mpc21"
                else None,
            )
            for j, k in enumerate(("net_or_solve", "update", "control")):
                values = v[v[:, j] > 0, j]
                row[k + "_p50"], row[k + "_p99"] = (
                    np.percentile(values, [50, 99]) if len(values) else (None, None)
                )
            results.append(row)
    write(folder / "timing.tsv", results)


if __name__ == "__main__":
    z = Path(sys.argv[1])
    folder = z / "eval"
    for suite in sys.argv[2:]:
        if suite == "prepare":
            prepare(z, folder)
        elif suite == "manual":
            manual(folder)
        elif suite == "timing":
            timing(folder)
        else:
            road(folder, suite, get_plan(folder, suite))
