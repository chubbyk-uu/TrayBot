"""用冻结策略检查实际采到的转向、地形接触与终止。每个场景只统计首局。"""

import argparse
from pathlib import Path

import numpy as np
from drive_course import plan
from v8_archive import save
from v76pure_sample import EMPTY, Sampler, metrics, native

SAC_TRAY = Path("reference/rl-v84/pad/ema-1700.npy")


def policies():
    from v8_baseline import frozen_chassis, tray_weights
    from v8_stop import parent
    return {"ppo": (frozen_chassis(), tray_weights()[2]), "sac": (parent(8050), np.load(SAC_TRAY))}


def describe(s, m):
    left = m["contact_l"] > 0
    right = m["contact_r"] > 0
    touched = left | right
    turn = abs(m["yaw"]) > .1
    end = native.reasons[int(m["end"][-1])]
    if end == "numeric" or not m["end"][-1]:
        raise ValueError(s)
    lane = s.get("spawn", -1)
    shoulder = np.zeros(len(left), bool)
    if lane in (1, 2):
        offset = abs(m["y"] - (10 if lane == 1 else 14))
        shoulder = (offset > 1.) & (offset < 1.95) & touched
    w = m["raw_w"]
    first = np.flatnonzero(touched)
    rev = np.min(w) < -.05 and np.max(w) > .05
    steer = np.maximum(abs(w), abs(m["mid_raw_w"])) > .05
    air_l, air_r = m["air_ms_l"].sum(), m["air_ms_r"].sum()
    return dict(seed=s["seed"], group=s["group"], task=s["task"], sport=int(s["sport"]),
                height=s["height"], mode=s["mode"], fixed=int(s["fixed"]), lane=lane,
                end=end, seconds=round(float(m["dt"].sum(dtype=float)), 4),
                left=int(left.any()), right=int(right.any()), single=int((left ^ right).any()),
                turn_contact=int((turn & touched).sum()), steer_contact=int((steer & touched).sum()),
                reverse_steer=int(rev), air_l_ms=int(air_l), air_r_ms=int(air_r),
                shoulder=int(shoulder.any()), land=int(m["touchdown"].sum()),
                crossed=int(np.max(abs(m["y"])) >= 12) if lane == 0 else "",
                after_1s=int(first.size > 0 and first[0] + 50 < len(w)),
                peak_mm=round(float(1000*m["ball_peak"].max()), 3))


def probe(specs, drive, tray):
    # Group long holds separately. A pool must not compare a reset episode to a first start.
    pool = Sampler(specs)
    pieces = []
    for j in range(0, max(s["seconds"] for s in specs)*50, 512):
        a = metrics(pool.collect(drive, tray, count=512))
        pieces.append({k: v.copy() for k, v in a.items()})
        if (a["episode"][:, -1] > 0).all():
            break
    rows = {k: np.concatenate([p[k] for p in pieces], 1) for k in pieces[0]}
    for i, s in enumerate(specs):
        yield describe(s, {k: v[i, rows["episode"][i] == 0] for k, v in rows.items()})


def main(out):
    out.mkdir(exist_ok=True, parents=True)
    drive, tray = policies()["sac"]
    rows = []
    for fixed in (True, False):
        for bank in range(4):
            group = plan(bank, fixed=fixed)
            for lo, hi in [(0, 22), (22, 64), (64, 128)]:
                subset = [s for s in group if lo < s["seconds"] <= hi]
                if subset:
                    rows.extend(probe(subset, drive, EMPTY if fixed else tray))
    save(out / "coverage.tsv.gz", rows)
    for fixed in (1, 0):
        for g in dict.fromkeys(r["group"] for r in rows):
            a = [r for r in rows if r["fixed"] == fixed and r["group"] == g]
            print(fixed, g, len(a), sum(r["end"] == "time" for r in a),
                  sum(r["left"] or r["right"] for r in a),
                  sum(r["turn_contact"] > 0 for r in a),
                  sum(r["shoulder"] for r in a), sum(r["crossed"] or 0 for r in a))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    main(parser.parse_args().out)
