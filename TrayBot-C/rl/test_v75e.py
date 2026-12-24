"""Deployment equivalence, saturation authority and CPU-0 decision time."""

import gzip
import json
import sys
from pathlib import Path

import numpy as np
import torch
import v71_native as native
from e6 import REF, normalize, write
from v7 import ROOT, init
from v7 import native as drive
from v74 import WORLD, Grid, engine
from v74_eval import replay
from v75d_course import Sampler, specs
from v75e import BASE, FEATURES, PARAMS, WIDTH, model


def cases():
    with gzip.open(REF / "rl-v7/transitions/plan.jsonl.gz", "rt") as f:
        return [normalize(json.loads(line)) for line in f][15:]


def authority(w, out):
    rows = []
    plan = [
        dict(c, servo_trace=True)
        for c in cases()
        if c["seed"] in (160000015, 160000041)
    ]
    assert len(plan) == 2
    reports, data = engine(FEATURES)(plan, w)
    for c, m, x in zip(plan, reports, data, strict=True):
        # Use the maximal world target, not the relative joint angle.
        t = x[: m["counts"]["physics"] : 20]
        k = np.argmax(abs(t[:, 33]))
        goal = t[k, 33].item()
        raw = 2 * np.arctanh(np.clip(goal / 0.48, -0.999999, 0.999999))
        for scale in (0.2, 1.0, 2.0):
            d = -np.copysign(scale, raw)
            post = native.combine75e(
                [0.0, 0.0, 0.0, raw], [0.0, 0.0, 0.0, d], [0.0, 0.0]
            )[3]
            pre = 0.48 * np.tanh(0.5 * (raw + d))
            np.testing.assert_allclose(
                post, np.clip(goal + 0.24 * d, -0.48, 0.48), atol=1e-6
            )
            rows.append(
                {
                    "seed": c["seed"],
                    "seconds": 0.02 * k,
                    "delta": d,
                    "goal_deg": np.rad2deg(goal),
                    "joint_deg": np.rad2deg(t[k, 21]),
                    "before_deg": np.rad2deg(pre),
                    "after_deg": np.rad2deg(post),
                }
            )
    write(out / "authority.tsv", rows)


@torch.no_grad()
def test(out):
    init(680000000)
    out.mkdir()
    rng = np.random.default_rng(680000000)
    a = model("cpu").actor
    old = np.load(BASE)
    w = a.export()
    assert len(w) == len(old) + PARAMS and not w[-260:].any()
    np.testing.assert_array_equal(w[:-PARAMS], old)
    plan = cases()
    for half in (False, True):
        road = [dict(plan[i], half=half) for i in (3, 15, 35, 41)]
        _, x = engine(WORLD)(road, old)
        _, y = engine(FEATURES)(road, w)
        np.testing.assert_array_equal(x, y)
        cmd = np.zeros((1500, 2))
        cmd[150:400] = [1.2, 0.6]
        cmd[500:800] = [-1.1, -0.4]
        c = {"seed": 5, "sport": True, "arena": False}
        np.testing.assert_array_equal(
            replay(c, old, WORLD, half, cmd)[1], replay(c, w, FEATURES, half, cmd)[1]
        )
    authority(w, out)
    a.net[-1].weight.normal_(0, 0.002)
    w = a.export()
    b = Sampler([dict(c, features=FEATURES) for c in specs(8)]).sample(
        w, rng.standard_normal((48, 256, 4), dtype="f") * 0.01, Grid()
    )
    x = torch.from_numpy(b[:, :, :WIDTH].copy()).flatten(0, 1)
    y = a(x)
    assert np.isfinite(b).all() and y.abs().max() > 0
    np.testing.assert_allclose(y.numpy(), b[..., 416:420].reshape(-1, 4), atol=2e-5)
    torch.testing.assert_close(a(x[:, a.perm] * a.sign), y * a.flip)
    b[..., 172:208] = rng.normal(size=b[..., 172:208].shape)
    assert torch.equal(y, a(torch.from_numpy(b[..., :172]).flatten(0, 1)))
    quiet = (x[:, 27] == 0) & (x[:, 28] == 0)
    assert quiet.any() and not y[quiet].any()
    for k in range(4):
        delta = np.zeros(4)
        delta[k] = 10.0
        target = native.combine75e([0.0] * 4, delta, [41.0, -41.0])
        assert np.max(np.abs(target[:2])) <= 42.0 and np.max(np.abs(target[2:])) <= 0.48
    print(
        "双步长零输出、观测隔离、镜像及推理最大差",
        np.max(abs(y.numpy() - b[..., 416:420].reshape(-1, 4))),
    )


def timing(w, out):
    import os

    os.sched_setaffinity(0, {0})
    spec = dict(cases()[0], drive_features=FEATURES)
    samples = []
    for i in range(7):
        raw, _, timing = drive.evaluate(
            str(ROOT), json.dumps([spec]), w, 1, np.empty((0, 2))
        )
        assert json.loads(raw)[0]["end"] == "time"
        if i:
            samples.append(timing[0, ::20])
    z = np.concatenate(samples)
    assert z.shape == (4800, 3) and np.all(z[:, 0] > 0)
    write(
        out,
        [
            {
                "metric": name,
                "n": len(z),
                "p50_us": np.median(col),
                "p99_us": np.quantile(col, 0.99),
            }
            for name, col in zip(
                ("inference", "control", "with_sensing"), z.T, strict=True
            )
        ],
    )


if __name__ == "__main__":
    if len(sys.argv) == 2:
        test(Path(sys.argv[1]))
    else:
        w = (
            np.load(sys.argv[1])
            if sys.argv[1] != "zero"
            else model("cpu").actor.export()
        )
        timing(w, Path(sys.argv[2]))
