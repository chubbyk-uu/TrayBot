"""V7.5-F fixed comparison. Freeze before running the additional roads."""

import json
import os
from argparse import ArgumentParser
from pathlib import Path

import numpy as np
from e6 import ROOT, check, digest, normalize, write
from v5 import manifest
from v6_pool import cases
from v7 import native
from v74 import engine
from v74_compare import pad_check
from v75f import RAPID, SCALE, pack
from v75f_eval import D, E, compare, development, evaluate, frozen
from v753_eval import study

START = 710000000
N = 96


def freeze(out):
    out.mkdir()
    plan = cases(START, N)
    seeds = {s["spec"]["seed"] for s in plan}
    check(seeds == set(range(START, START + N)), "unexpected seeds")
    check(
        not seeds.intersection(c["seed"] for c in development()), "development overlap"
    )
    check(
        len(
            {
                json.dumps(
                    {k: v for k, v in normalize(s).items() if k != "seed"},
                    sort_keys=True,
                )
                for s in plan
            }
        )
        == N,
        "duplicate road",
    )
    manifest(out / "roads.jsonl", plan)
    np.save(out / "actor.npy", pack(scale=SCALE))
    config = {
        "features": RAPID,
        "scale": SCALE,
        "seed": START,
        "count": N,
        "actor": digest(out / "actor.npy"),
        "D": digest(D / "actor.npy"),
        "E": digest(E / "actor.npy"),
        "roads": digest(out / "roads.jsonl"),
    }
    (out / "config.json").write_text(json.dumps(config, indent=2) + "\n")


def verify(out):
    c = json.loads((out / "config.json").read_text())
    for name, path in (
        ("actor", out / "actor.npy"),
        ("D", D / "actor.npy"),
        ("E", E / "actor.npy"),
        ("roads", out / "roads.jsonl"),
    ):
        check(digest(path) == c[name], name)
    check((c["features"], c["scale"]) == (RAPID, SCALE), "configuration")
    w = np.load(out / "actor.npy")
    np.testing.assert_array_equal(w, pack(scale=SCALE))
    return w


def extra(out, w):
    study(out / "extended", [("F", w)], flags=RAPID, evaluate=engine(RAPID))
    pad_check(["F"], [w], [RAPID], out)


def roads(out, w):
    dest = out / "paired"
    dest.mkdir()
    plan = [
        dict(normalize(json.loads(line)), shift=0)
        for line in (out / "roads.jsonl").read_text().splitlines()
    ]
    results = []
    for arm, (flags, actor) in [("D", frozen(D)), ("E", frozen(E)), ("F", (RAPID, w))]:
        rows = list(evaluate(plan, flags, actor, dest if arm == "F" else None))
        write(dest / f"{arm}.tsv", rows)
        results.append(rows)
    compare(dest, "new", *results)


def latency(out, w):
    os.sched_setaffinity(0, {0})
    rows = []
    for i in (0, 17):
        spec = development()[i]
        spec.pop("shift")
        spec.update(drive_features=RAPID)
        samples = []
        for repeat in range(7):
            raw, _, timing = native.evaluate(
                str(ROOT), json.dumps([spec]), w, 1, np.empty((0, 2))
            )
            check(json.loads(raw)[0]["end"] == "time", "short timing trace")
            if repeat:
                samples.append(timing[0, ::20])
        values = np.concatenate(samples)
        check(values.shape == (4800, 3) and np.all(values > 0), "latency")
        for metric, col in zip(
            ("inference", "control", "with_sensing"), values.T, strict=True
        ):
            rows.append(
                {
                    "seed": spec["seed"],
                    "metric": metric,
                    "n": len(col),
                    "p50_us": np.median(col),
                    "p99_us": np.quantile(col, 0.99),
                    "maximum_us": col.max(),
                }
            )
    write(out / "latency.tsv", rows)


if __name__ == "__main__":
    cli = ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument(
        "steps", nargs="+", choices=["freeze", "extra", "roads", "latency"]
    )
    args = cli.parse_args()
    for step in args.steps:
        if step == "freeze":
            freeze(args.out)
        else:
            {"extra": extra, "roads": roads, "latency": latency}[step](
                args.out, verify(args.out)
            )
