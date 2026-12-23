"""V6.1 只扩展可见量。前 115 列沿用 V6，列 114 改记整形后的评分参考。"""

import json
import numpy as np
from e6 import REF, ROOT, check, normalize, native, problems
from v5 import Batch
from v6_pool import cases
from manual_check import sticks


def pd(hz):
    return np.load(REF / f"rl-v6/credit/episode{hz}-103100000-16.npy")


def plan(seed):
    pool = cases(seed, 24)
    for j in range(6):
        s = dict(seed=seed + j, kind="flat", speed=1.2, test="drive")
        pool[j] = dict(id=f"drive/{seed + j}", spec=s, sport=bool(j % 2))
    for j in range(6, 12):
        rng = np.random.default_rng(seed + j)
        v = rng.uniform(0.45, 2.9)
        s = dict(seed=seed + j, kind="flat", speed=v)
        if j == 7:
            s.update(maneuver="brake")
        if j in (8, 9):
            s.update(maneuver="turn" if j == 8 else "slalom", yaw=rng.choice([-0.5, 0.5]))
        if j == 10:
            s.update(kind="wave", mm=rng.uniform(3, 8))
        if j == 11:
            s.update(kind="route", grade=rng.uniform(4, 10), mm=rng.uniform(4, 11), length=6, speed=1.2)
        pool[j] = dict(id=f"regular/{seed + j}", spec=s)
    # Diversify the challenge set without changing any evaluation case.
    for j, kind in [(12, "step"), (13, "groove"), (14, "pit")]:
        s = pool[j]["spec"]
        rng = np.random.default_rng(seed + j)
        s.update(
            kind=kind,
            speed=rng.uniform(1.4, 3),
            mm=rng.uniform(5, 16 if j == 12 else 44),
            side=rng.choice(["left", "right"]),
            length=0.24,
            sharp=j != 14,
        )
        for k in ("maneuver", "yaw"):
            s.pop(k, None)
        pool[j]["id"] = f"{kind}/{seed + j}"
    return pool


def commands(c):
    seed = c["spec"]["seed"]
    sport = c["sport"]
    rng = np.random.default_rng(seed)
    if seed % 5 in (0, 1):
        return sticks(dict(seed=seed, seconds=16, sport=sport))
    cmd = np.zeros((1600, 2))
    for start in range(80, 1160, 180):
        v, w = rng.uniform(-1, 1, 2)
        cmd[start : start + 180] = [v, w] if rng.random() > 0.18 else [0.0, 0.0]
    return cmd * ([1.9, 2.0] if sport else [1.2, 0.6])


def run(group, hz, weights, noise=None, record=False, jobs=24):
    specs = [normalize(c) for c in group]
    check(len({s.get("half", False) for s in specs}) == 1, "步长不一致")
    cmd = np.zeros((len(group), 1600, 2))
    for i, (c, s) in enumerate(zip(group, specs, strict=True)):
        if s.get("test") == "drive":
            s["sport"] = c["sport"]
            cmd[i] = commands(c)
    if noise is None:
        noise = np.zeros((len(group), 16 * hz, 4), "f")
    raw, data, x = native.v61(
        str(ROOT), json.dumps(specs, allow_nan=False), hz, weights, noise, jobs, record, cmd
    )
    rows = json.loads(raw)
    check(np.isfinite(data).all(), "采样数值异常")
    for c, r in zip(group, rows, strict=True):
        check(r["valid"] and r["end"] != "numeric", c)
        r.update(
            id=c["id"], positive_J=sum(r["cost"]["positive_J"]), negative_J=sum(r["cost"]["negative_J"])
        )
        if "road" in r:
            r.update(entry_mps=r["road"]["entry_mps"], issues="|".join(problems(r)))
            check(r["pass"] == (not r["issues"]), c)
    return Batch(rows, data, x, hz)


def visible(z):
    return np.concatenate([z[..., :48], z[..., 115:]], axis=-1)
