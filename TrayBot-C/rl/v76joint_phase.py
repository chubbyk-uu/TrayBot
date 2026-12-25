"""原样保留三条锐边开发路，只改变起点和左右侧，复核相位敏感性。"""
import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import v76_native
from e6 import ROOT
from v761_eval import simulate
from v761b_eval import roads
from v76pure_eval import save
from v76pure_report import read


def sweep():
    for name, s in roads():
        if s["seed"] not in (160000005, 160000015, 160000017):
            continue
        for half in (False, True):
            for side in ("left", "right"):
                for ms in range(0, 20, 2):
                    case = dict(s, profile="level", side=side, half=half,
                                start=s["start"] + .001*ms*s["speed"])
                    meta = dict(id=name, half=half, mirrored=side != s["side"], side=side,
                                nominal_ms=ms, start=case["start"])
                    yield meta, case


def trial(weights, workers):
    cases = list(sweep())
    assert len(cases) == 120
    if weights is None:
        specs = json.dumps([s for _, s in cases])
        results = json.loads(v76_native.fixed_mpc(str(ROOT), specs, workers))
    else:
        def run(c):
            return simulate(weights, dict(c[1], pure=True, audit=True))[0]
        with ThreadPoolExecutor(workers) as pool:
            results = list(pool.map(run, cases))
    rows = []
    for (meta, _), m in zip(cases, results, strict=True):
        assert m["valid"] and m["ball_peak_mm"] < 1e-6
        rows.append(dict(**meta, end=m["end"], passed=m["pass"], speed=m["speed_mae"],
                         yaw=m["yaw_mae"], stop=m["stop_mae"], duration=m["duration_s"]))
    return rows


def verify(rows, path):
    old = {(r["id"], r["half"]):r for r in read(path) if r["profile"] == "level"}
    for row in rows:
        if row["nominal_ms"] == 0 and not row["mirrored"]:
            before = old[row["id"], str(row["half"])]
            for k in ("end", "passed", "speed", "yaw", "stop"):
                assert (str(row[k]) if row[k] is not None else "") == before[k], (row, before)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("scores", type=Path)
    p.add_argument("--weights", type=Path, help="omit for the fixed-ball V2.1 control")
    p.add_argument("--workers", type=int, default=8)
    a = p.parse_args()
    data = trial(np.load(a.weights) if a.weights else None, a.workers)
    verify(data, a.scores)
    save(a.out, data)
    for half in (False, True):
        for mirrored in (False, True):
            g = [r for r in data if r["half"] == half and r["mirrored"] == mirrored]
            print(half, mirrored, sum(r["passed"] for r in g), sum(r["end"] == "time" for r in g))
