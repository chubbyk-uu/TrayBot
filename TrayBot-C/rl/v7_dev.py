"""独立的驾驶开发检查。正式计分同样调用原生 Evaluation。"""

import json
from pathlib import Path
import sys
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from e6 import ROOT, check, normalize, problems, write
from v5 import batches, manifest
from v6_pool import cases
from manual import frozen, measure, commands
from v41_idle import stick
from v7 import native

DEV = 160000000


def sample(group, model, bench=False):
    a, hz, w = model
    if w is None:
        from v61_eval import sample as baseline

        return baseline(group, model, bench)
    specs = [normalize(c) for c in group]
    raw, x, t = native.evaluate(
        str(ROOT), json.dumps(specs, allow_nan=False), w, 1 if bench else 24, np.empty(0)
    )
    rows = json.loads(raw)
    for c, r in zip(group, rows, strict=True):
        check(r["valid"] and r["end"] != "numeric", c)
        r.update(
            id=c["id"], positive_J=sum(r["cost"]["positive_J"]), negative_J=sum(r["cost"]["negative_J"])
        )
        if "road" in r:
            r.update(entry_mps=r["road"]["entry_mps"], issues="|".join(problems(r)))
            check(r["pass"] == (not r["issues"]), c)
    return rows, x, t if bench else None


def replay(c, w, h, cmd):
    spec = dict(seed=c["seed"], speed=1.2, kind="flat", half=h, arena=c["arena"], sport=c["sport"])
    raw, x, _ = native.evaluate(str(ROOT), json.dumps([spec]), w, 1, cmd)
    m = json.loads(raw)[0]
    n = (m["counts"]["physics"] + int(h)) // (1 + int(h))
    check(m["valid"] and m["end"] != "numeric" and np.isfinite(x[0, :n]).all(), c)
    return m, x[0, :n]


def flat():
    return [
        dict(id=f"flat/{i}", spec=dict(seed=DEV + 100 + i, kind="flat", speed=s, yaw=y, maneuver=m))
        for i, (s, y, m) in enumerate(
            [
                (s, y, m)
                for s in [0.3, 1.2, 1.9, 2.5, 3.0]
                for y, m in [(0, "straight"), (0.5, "slalom"), (0, "brake")]
            ]
        )
    ]


def dev(z, w, quick=False):
    z.mkdir()
    roads = flat() if quick else flat() + cases(DEV, 48)
    manifest(z / "plan.jsonl", roads)
    rows = []
    for group in batches(roads):
        stats, x, _ = sample(group, ("v7", 50, w))
        for i, r in enumerate(stats):
            n = r["counts"]["physics"]
            if quick or r["end"] != "time":
                np.savez_compressed(
                    z / (r["id"].replace("/", "_") + ".npz"),
                    x=x[i, max(0, n - 2000 if not quick else 0) : n].astype("f"),
                )
            rows.append(
                dict(
                    id=r["id"],
                    passed=r["pass"],
                    end=r["end"],
                    seconds=r["duration_s"],
                    ball=r["ball_rms_mm"],
                    peak=r["ball_peak_mm"],
                    speed=r["speed_mae"],
                    yaw=r["yaw_mae"],
                    stop=r.get("stop_mae"),
                )
            )
    write(z / "road.tsv", rows)
    for g in [rows[:15], rows[15:]]:
        if g:
            print(
                "roads",
                len(g),
                sum(r["passed"] for r in g),
                sum(r["end"] == "time" for r in g),
                np.mean([r["speed"] for r in g if r["speed"] is not None]),
            )
    if quick:
        return
    from v7_a import evaluate, parked, pool, summary

    standing, park = [], []
    for h in (False, True):
        a = evaluate(pool(train=False, half=h), w, 0, h)
        standing.extend(a)
        park.append(parked(w, h))
        print(
            "stationary",
            h,
            summary(a)["passed"],
            summary(a)["worst"],
            park[-1]["net_mm"],
            park[-1]["pitch_deg"],
        )
    write(z / "stand.tsv", standing)
    write(z / "park.tsv", park)

    def drive(c):
        cmd = stick() if c["id"] == "pad" else commands(c)
        m, x = replay(c, w, False, cmd)
        if c["id"] in ("idle-0", "pad") or m["end"] != "time":
            np.savez_compressed(z / (c["id"] + ".npz"), x=x[-2000:].astype("f"))
        return measure(c, "v7", False, m, x, cmd)

    with ThreadPoolExecutor(20) as ex:
        rows = list(ex.map(drive, [*frozen(), dict(id="pad", arena=True, sport=False, seed=0)]))
    write(z / "drive.tsv", rows)
    print(
        "drive",
        len(rows),
        sum(r["passed"] for r in rows),
        sum(r["end"] == "time" for r in rows),
        [(r["case"], r["seconds"], r["net"], r["peak"]) for r in rows if r["case"] in ("idle-0", "pad")],
    )


if __name__ == "__main__":
    dev(Path(sys.argv[1]), np.load(sys.argv[2]), len(sys.argv) > 3)
