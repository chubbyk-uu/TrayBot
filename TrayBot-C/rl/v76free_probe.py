"""只用独立流 9，同一初态、同一标准正态抽样，检查 2b 续训探索的物理影响。"""
import argparse
from pathlib import Path

import numpy as np
from v76free_course import course
from v76pure_audit import table
from v76pure_sample import Sampler, metrics, FIELDS
from v76tray import frozen_chassis

BASE = Path("reference/rl-v76/pure/tray-flat")
SIGMA = (.023991402, .03528234)


def probe():
    drive = frozen_chassis()
    tray = np.load(BASE / "ema.npy")
    data = []
    for bank in range(10, 15):
        _, specs = course("2b", bank, stream=9)
        z = np.random.default_rng(90200 + bank).standard_normal((48, 800, 4), dtype="f")
        z[..., :2] = 0
        z[..., 2:] *= SIGMA
        for scale in (0., .5, 1.):
            rows = Sampler(specs).collect(drive, tray, noise=z*scale)[..., -len(FIELDS):]
            for spec, lane in zip(specs, rows, strict=True):
                m = metrics(lane)
                n = int(np.flatnonzero(m["end"] > 0)[0]) + 1 if m["end"].any() else len(lane)
                data.append(dict(group=spec["group"], task=spec["task"], seed=spec["seed"],
                                 scale=scale, n=n, end=int(m["end"][n-1]),
                                 entered=int(np.any(m["left"][:n]+m["right"][:n])),
                                 peak=1000*m["ball_peak"][:n].max(),
                                 rms=1000*np.sqrt(np.mean(m["ball_rms"][:n]**2)),
                                 over004=np.mean(m["tray_slew"][:n] > .004)))
    return data


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    rows = probe()
    table(p.parse_args().out, rows)
    for scale in (0., .5, 1.):
        for group in ("hold", "drive", "road"):
            rr = [r for r in rows if r["scale"] == scale and
                  ("hold" if r["task"] == "hold" else "road" if r["group"] in
                   ("single", "combined", "arena") else "drive") == group]
            print(scale, group, len(rr), sum(r["end"] > 1 for r in rr), sum(r["entered"] for r in rr),
                  np.mean([r["rms"] for r in rr]), np.mean([r["over004"] for r in rr]))
