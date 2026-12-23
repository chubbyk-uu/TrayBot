"""主步长开发对照。不同干预不用于回选冻结权重。"""

import sys
from pathlib import Path

import numpy as np
import torch
from e6 import REF, check, write
from v72 import D
from v72_train import stationary
from v752_eval import evaluate, parked
from v753 import BASE, actor, calibrate, rest, solve


def models():
    w = np.load(BASE / "actor.npy")
    yield "ema", w
    for gain in [0.75, 1.5, 2.0]:
        candidate = w.copy()
        candidate[: 256 * D].reshape(256, D)[:, 150] *= gain
        yield f"local-{gain:g}", candidate
    for name, axes in [("common", [0]), ("pitch", [2]), ("both", [0, 2])]:
        net = actor(w)
        solve(net, net(rest())[:, axes].T.flatten(), 0.05)
        yield name, net.export().astype("f")
    for name, scale in [("pos", [0.9, 1] * 2), ("vel", [1, 0.9] * 2)]:
        yield name, calibrate(w, scale)
    for pct in (90, 80, 70, 60, 50, 40):
        yield f"both-{pct}", calibrate(w, [pct / 100] * 4)


def run(out):
    torch.set_num_threads(1)
    out.mkdir()
    table = []
    impulse = []
    for name, w in models():
        rows = list(parked(w, False))
        table.extend(dict(arm=name, **r) for r in rows)
        if name == "both-50":
            np.testing.assert_array_equal(w, np.load(REF / "rl-v753/actor.npy"))
        if name in ("ema", "both", "both-60", "both-50", "both-40"):
            impulse.extend(
                dict(arm=name, **r) for r in stationary(w, evaluate=evaluate)
            )
        for r in rows:
            if r["end"] != "time":
                case = {
                    "height": r["height"],
                    "mode": r["mode"],
                    "kind": "flat",
                    "test": "stand",
                    "speed": 1.2,
                    "seed": 150000000,
                    "ms": 128000,
                    "yaw": 0.0,
                }
                m, x = evaluate([case], w)
                check(m[0]["end"] == r["end"], name)
                n = m[0]["counts"]["physics"]
                np.savez_compressed(
                    out / f"{name}-{r['height']}-{r['mode']}.npz",
                    trace=x[0, max(0, n - 2000) : n],
                )
        print(
            name,
            sum(r["passed"] for r in rows),
            round(max(r["net"] for r in rows), 3),
            round(max(r["pitch"] for r in rows), 4),
        )
    write(out / "ablation.tsv", table)
    write(out / "impulse.tsv", impulse)


if __name__ == "__main__":
    run(Path(sys.argv[1]))
