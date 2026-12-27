"""比较实录、原始练习和扩充课程。只对实际执行到的训练步计数。"""

import argparse
from pathlib import Path

import numpy as np
from drive_course import limits
from drive_coverage import policies
from drive_motion import training_bank
from drive_suite import inputs, recorded
from v8_archive import save
from v76pure_sample import Sampler, metrics, native


def actions(cmd, sport):
    v, w = cmd.T
    vmax, wmax = limits(sport)
    active = np.flatnonzero(abs(w) > .08*wmax)
    turns = active[1:][(np.diff(active) <= 50) & (w[active[:-1]]*w[active[1:]] < 0)]
    reverse = np.zeros(len(cmd), bool)
    reverse[turns] = True
    changed = np.r_[False, (np.diff(cmd, axis=0) != 0).any(axis=1)]
    # At least 5 changed samples within the preceding 200 ms and steering travel
    # of at least 8% of the profile. Ignore tiny ADC movements in this indicator.
    def total(a):
        p = np.cumsum(np.r_[0., a])
        return p[1:] - p[np.maximum(0, np.arange(len(a))-19)]
    steering = (total(changed) >= 5) & (total(np.r_[0., abs(np.diff(w))]) >= .08*wmax)
    return dict(change=changed, active=steering, reverse=reverse,
                fast=(v > .8*vmax), fast_turn=(v > .8*vmax) & (abs(w) > .3*wmax),
                trim=(abs(w) > .05) & (abs(w) < .25*wmax),
                turn=abs(w) > .1, brake_turn=(abs(v) < .05) & (abs(w) > .08*wmax))


def counts(cmd, sport, zone):
    a = actions(cmd, sport)
    return dict(ticks=len(cmd), contact=int(zone.sum()),
                **{k:int(x.sum()) for k,x in a.items()},
                **{"on_"+k:int((x & zone).sum()) for k,x in a.items()})


def measure(specs, actor):
    pool = Sampler(specs)
    done = set()
    parts = []
    for j in range(0, max(s["seconds"] for s in specs)*50, 500):
        a = metrics(pool.collect(*actor, count=500))
        parts.append({k:a[k].copy() for k in ("end", "dt", "episode", "contact_l", "contact_r",
                                             "air_ms_l", "air_ms_r", "touchdown", "yaw")})
        done.update(np.flatnonzero(a["end"].any(axis=1)))
        if len(done) == len(specs):
            break
    for i, s in enumerate(specs):
        m = {k:np.concatenate([p[k][i] for p in parts]) for k in parts[0]}
        first = m["episode"] == 0
        m = {k:v[first] for k,v in m.items()}
        assert m["end"][-1]
        zone = (m["contact_l"] > 0) | (m["contact_r"] > 0)
        length = int(np.ceil(np.round(m["dt"].sum(dtype=float)*100, 3)))
        cmd = inputs(s)[0][:length]
        left = np.flatnonzero((m["contact_l"] > 0) & (m["contact_r"] == 0))
        right = np.flatnonzero((m["contact_r"] > 0) & (m["contact_l"] == 0))
        air = (m["air_ms_l"] > 0) | (m["air_ms_r"] > 0)
        flips = np.flatnonzero(actions(cmd, s["sport"])["reverse"]) // 2
        # Exposure within 200 ms on either side. Distinguish exact contact from
        # a delayed countersteer after touchdown or one just before impact.
        def overlap(mask):
            return sum(mask[max(0,j-10):j+11].any() for j in flips)
        yield dict(seed=s["seed"], sport=int(s["sport"]), group=s["group"], task=s["task"],
                   lane=s.get("lane", s["kind"]), spawn=s.get("spawn",""),
                   first=s.get("station_order",[""])[0], height=s["height"], mode=s["mode"],
                   sustained=int(s.get("sustained",False)), near_contact=overlap(zone),
                   near_air=overlap(air), near_land=overlap(m["touchdown"]),
                   end=native.reasons[int(m["end"][-1])], land=int(m["touchdown"].sum()),
                   both_sides=int(bool(len(left) and len(right))),
                   **counts(cmd, s["sport"], np.repeat(zone, 2)[:len(cmd)]))


def run(out):
    out.mkdir(exist_ok=True)
    actor = policies()["sac"]
    rows = []
    for name in ("standard", "sport1", "sport2", "step"):
        cmd, _ = recorded(name)
        rows.append(dict(group="record", task=name, sport=int(name != "standard"),
                         **counts(cmd, name!="standard", np.zeros(len(cmd), bool))))
    for bank in range(11):
        group = training_bank(bank, fixed=False)
        for lo, hi in [(0, 28), (28, 64), (64, 128)]:
            subset = [s for s in group if lo < s["seconds"] <= hi]
            if subset:
                rows.extend(dict(bank=bank, **r) for r in measure(subset, actor))
    save(out/"intent.tsv.gz", rows)
    print(len(rows), "summaries")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    run(parser.parse_args().out)
