"""固定权重后再测非预设高度、驻车再起步，以及既有高速和光幕扰动回归。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import REF, check, write
from manual import measure
from v74 import WORLD
from v74_eval import replay
from v752_eval import FAST, evaluate, parked, sweep
from v753 import BASE


def intermediate(w, half, *, evaluate=evaluate):
    plan = [
        dict(
            s,
            height=680 + 100 * (i // 2),
            speed=1.2,
            test="stand",
            seed=490000000 + i,
            ms=128000,
            half=half,
            yaw=0.0,
        )
        for i, s in enumerate(FAST[:8])
    ]
    reports, data = evaluate(plan, w)
    for s, r, x in zip(plan, reports, data, strict=True):
        x = x[: r["counts"]["physics"]]
        net = np.linalg.norm(x[-1, 3:5]) * 1000
        stride = 20 * (1 + half)
        f = x[stride - 1 :: stride][-1200:]
        pitch, roll = np.rad2deg(f[:, 6:8].std(0))
        yield {
            "height": s["height"],
            "mode": s["mode"],
            "half": half,
            "end": r["end"],
            "rms": r["ball_rms_mm"],
            "net": net,
            "pitch": pitch,
            "roll": roll,
            "passed": r["duration_s"] == 128
            and r["end"] == "time"
            and net < 10
            and pitch < 0.2,
        }


def restart(job, *, flags=WORLD):
    arm, w, half, i = job
    seed = 490001000 + i
    rng = np.random.default_rng(seed)
    cmd = np.zeros((12800, 2))
    # Leave room after braking for a 24 s idle window, then start again.
    for j in range(3):
        start = 200 + 4200 * j
        cmd[start : start + 700] = [
            (-1) ** (i + j) * rng.uniform(0.7, 1.2),
            (-1) ** j * rng.uniform(0.25, 0.6),
        ]
    c = {"id": f"restart-{i}", "seed": seed, "arena": False, "sport": False}
    m, x = replay(c, w, flags, half, cmd)
    row = measure(c, arm, half, m, x, cmd)
    for j in range(3):
        stop = 9000 + j * 42000
        lo, hi = stop + 10000, stop + 34000
        check(
            hi <= len(cmd) * 10 and not np.any(cmd[lo // 10 : hi // 10]),
            "moving parking window",
        )
        f = x[lo:hi]
        if len(f) == 24000:
            row[f"locked{j}"] = np.mean(f[:, 25])
            row[f"pitch{j}_deg"] = np.degrees(f[:, 0].std())
            row[f"roll{j}_deg"] = np.degrees(f[:, 1].std())
            row[f"motion{j}_mm"] = 1000 * np.linalg.norm(f[-1, 10:12] - f[0, 10:12])
            row[f"ball{j}_mm"] = 1000 * np.sqrt(np.square(f[:, 2:4]).sum(1).mean())
        else:
            row[f"locked{j}"] = row[f"pitch{j}_deg"] = row[f"roll{j}_deg"] = "NA"
            row[f"motion{j}_mm"] = row[f"ball{j}_mm"] = "NA"
    return row


def study(out, models=None, *, flags=WORLD, evaluate=evaluate):
    out.mkdir()
    if models is None:
        models = [
            ("ema", np.load(BASE / "actor.npy")),
            ("park", np.load(REF / "rl-v753/actor.npy")),
        ]
    for name, fn in [("standard", parked), ("extra", intermediate)]:
        rows = [
            dict(arm=arm, **r)
            for arm, w in models
            for h in (False, True)
            for r in fn(w, h, evaluate=evaluate)
        ]
        write(out / (name + ".tsv"), rows)
        for arm, _ in models:
            for h in (False, True):
                s = [r for r in rows if r["arm"] == arm and r["half"] == h]
                print(
                    name,
                    arm,
                    h,
                    sum(r["passed"] for r in s),
                    max(r["net"] for r in s),
                    max(r["pitch"] for r in s),
                )
    with ThreadPoolExecutor(12) as ex:
        rows = list(
            ex.map(
                lambda job: restart(job, flags=flags),
                [
                    (arm, w, half, i)
                    for arm, w in models
                    for half in (False, True)
                    for i in range(6)
                ],
            )
        )
    write(out / "restart.tsv", rows)
    print("restart", sum(r["passed"] for r in rows), len(rows))
    rows = list(sweep(models[-1][1], evaluate=evaluate))
    check(len(rows) == 130, "extended")
    write(out / "expanded.tsv", rows)
    print("extended", sum(r["passed"] for r in rows))


if __name__ == "__main__":
    study(Path(sys.argv[1]))
