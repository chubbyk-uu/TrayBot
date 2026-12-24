"""Verify parking, manual replay and full-release flat gate on the same frozen policy."""

from pathlib import Path

import numpy as np
from e6 import read, write
from v72_diagnose import parked_spectrum, trace_windows
from v72_gate import gate
from v72_train import stationary
from v74 import engine
from v74_eval import manual
from v75f import FUSION, RAPID, pack


def diagnostics(out, flags):
    folder = out / "park"
    trace_windows(out, folder, folder)
    parked_spectrum(out, folder, folder, evaluate=engine(flags))


def flat(out, weights, flags=FUSION):
    sim = engine(flags)
    with (out / "actor.npy").open("xb") as f:
        np.save(f, weights)
    folder = out / "park"
    gate(out / "actor.npy", folder, evaluate=sim)
    write(
        folder / "stand.tsv",
        [r for h in (False, True) for r in stationary(weights, h, evaluate=sim)],
    )
    manual(out, folder, flags, "v75f")
    diagnostics(out, flags)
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
    from argparse import ArgumentParser

    cli = ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("scale", type=float, nargs="?", default=0.0)
    cli.add_argument("--turn", action="store_true")
    args = cli.parse_args()
    args.out.mkdir(exist_ok=True)
    flat(args.out, pack(scale=args.scale), RAPID if args.turn else FUSION)
