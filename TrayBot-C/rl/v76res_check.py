"""Fixed-budget Pure 1b-Res probes, separate from training and scoring."""
import sys
from pathlib import Path

import numpy as np
from v7 import init
from v761_eval import simulate
from v761b_eval import roads
from v76pure_audit import table
from v76pure_sample import Sampler, inputs, metrics
from v76pure_train import RoadActor

BASE = Path("reference/rl-v76/pure/flat/ema.npy")


def check(out):
    out.mkdir()
    init(1661000000)
    w = np.load(BASE)
    zero = RoadActor(BASE).export()
    np.save(out / "ema.npy", zero)
    route = roads()
    checks, probes = [], []
    for half in (False, True):
        for n in (15, 41, 18, 45):
            name, spec = route[n]
            cfg = dict(spec, pure=True, audit=True, half=half)
            a, ta = simulate(w, cfg)
            b, tb = simulate(zero, cfg)
            np.testing.assert_array_equal(ta, tb)
            assert a == b
            checks.append(dict(half=half, case=name, frames=len(ta), columns=ta.shape[1],
                               end=a["end"], max_difference=0))
        for n in (15, 41):
            name, spec = route[n]
            case = dict(dict(fixed=True, seconds=16, height=830, mode="fixed_mass",
                             tilt=0., challenge={}, half=half), **spec)
            base = Sampler([case]).collect(zero, count=320)
            m = metrics(base)
            # Offline trigger only. No touch or road truth enters a policy.
            k = int(np.flatnonzero(m["front"][0])[0]) + 1
            assert not m["end"][0, :k+3].any()
            variants = [(axis, sign) for axis in (0, 1) for sign in (-1, 1)]
            z = np.zeros((len(variants), k+3, 4), dtype="f")
            for i, (axis, sign) in enumerate(variants):
                z[i,k,axis] = .10*sign
            rows = Sampler([case]*len(variants)).collect(zero, noise=z)
            for i, (axis, sign) in enumerate(variants):
                np.testing.assert_array_equal(rows[i,:k], base[0,:k])
                diff = inputs(rows)["wheel"][i,k] - inputs(base)["wheel"][0,k]
                t = metrics(rows)
                probes.append(dict(half=half, case=name, seconds=k*.02, axis=axis, sign=sign,
                                   effective_rad_s=12*diff[axis],
                                   peak_change_nm=t["wheel_peak"][i,k]-m["wheel_peak"][0,k],
                                   dv=t["v"][i,k]-m["v"][0,k], dyaw=t["yaw"][i,k]-m["yaw"][0,k]))
                assert diff[axis]*sign > 0 and abs(probes[-1]["dv"])+abs(probes[-1]["dyaw"]) > 1e-6
    table(out / "zero.tsv", checks)
    table(out / "authority.tsv", probes)
    print("identical frames", sum(r["frames"] for r in checks), "probes", len(probes))


if __name__ == "__main__":
    check(Path(sys.argv[1]))
