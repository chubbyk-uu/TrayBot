"""Verify parking, manual replay and full-release flat gate on the same frozen policy."""

import sys
from pathlib import Path

import numpy as np
from e6 import read, write
from v72_gate import gate
from v72_train import stationary
from v74 import engine
from v74_eval import manual
from v75f import FUSION, pack


def flat(out, weights):
    sim = engine(FUSION)
    with (out / "actor.npy").open("xb") as f:
        np.save(f, weights)
    folder = out / "park"
    gate(out / "actor.npy", folder, evaluate=sim)
    write(
        folder / "stand.tsv",
        [r for h in (False, True) for r in stationary(weights, h, evaluate=sim)],
    )
    manual(out, folder, FUSION, "v75f")
    for h in ("False", "True"):
        for sport in ("False", "True"):
            z = [
                r
                for r in read(folder / "manual.tsv")
                if r["case"] != "pad" and r["half"] == h and r["sport"] == sport
            ]
            print(
                h,
                sport,
                sum(r["passed"] == "True" for r in z),
                sum(r["end"] == "time" for r in z),
                np.mean([float(r["ball"]) for r in z]),
                max(float(r["peak"]) for r in z),
            )


if __name__ == "__main__":
    flat(
        Path(sys.argv[1]), pack(scale=float(sys.argv[2]) if len(sys.argv) > 2 else 0.0)
    )
