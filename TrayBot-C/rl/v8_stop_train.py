"""V8-2R2 只在换组时存取断点。训练输入来自新随机流。"""

import argparse
import json
import random
import time
from pathlib import Path

import numpy as np
import torch
import v8_course as course
from v7 import init
from v8_archive import save
from v8_stop import B, FineTune, pack, parent, sac, snapshot, v8r
from v76pure_sample import Sampler, inputs, metrics

clock = time.monotonic
SIZE = 1024
WARM = 150
CAPACITY = 1_048_576


def seed(start):
    return 2_014_000_000 + start * 100


def plan(start, bank):
    specs = course.plan(40 + bank, seed_base=seed(start))
    # Keep the full original motion, disturbance, obstacle and mixed-route pool.
    # Rotate two parked lanes and two straight through-runs into hill stops.
    parked = [i for i, s in enumerate(specs) if s["group"] == "park" and s["task"] != "restart"]
    straight = [
        i
        for i, s in enumerate(specs)
        if s["group"] == "slope"
        and s["seconds"] == 16
        and s["kind"] in ("uphill", "downhill")
        and not s.get("yaw")
    ]
    for slot, i in enumerate(parked[:2] + straight[:2]):
        rng = random.Random(specs[i]["seed"] + 32000)
        v = rng.uniform(0.82, 1.55)
        mode = (bank + slot) % 2
        h = (2 * bank + slot + bank // 5) % 5
        follow = (bank // 2 + slot) % 2
        specs[i] = {
            "group": "slope",
            "task": "slope_stop",
            "fixed": True,
            "seconds": 40,
            "seed": specs[i]["seed"],
            "height": 630 + 100 * h,
            "mode": ("fixed_mass", "linear_density")[mode],
            "kind": "downhill" if slot == bank % 4 else "uphill",
            "grade": rng.uniform(5, 15) if slot % 2 else rng.uniform(9, 14),
            "speed": v,
            "tilt": rng.uniform(-1.5, 1.5),
            "start": v * rng.uniform(5.9, 6.65),
            "length": v * rng.uniform(3.25, 4.05),
            "deck": "follow" if follow else "level",
            "follow": float(follow),
            "challenge": {},
        }
    assert len(specs) == 48 and sum(s["task"] == "slope_stop" for s in specs) == 6
    return specs


def collect(pool, net, rng, batch):
    normal = rng.standard_normal((48, 128, 4), dtype="f")
    rows, extra = sac.sample(pool, net.actor.native(), normal, B, bank_end=batch % 50 == 0)
    if not np.isfinite(rows).all():
        raise FloatingPointError("nonfinite rollout")
    data = pack(rows, extra, batch)
    m = metrics(rows)
    return data, {
        "batch": batch,
        "ends": int((m["end"] > 1).sum()),
        "sat": float(m["sat"].mean()),
        "hold": float(m["parked"].mean()),
        "reward": float(data[:, sac.R].mean()),
        "min_std": extra[..., 2:4].min().item(),
        "max_std": extra[..., 2:4].max().item(),
    }


def q_step(net, rows, eps):
    opt = net.optim[1]
    opt.zero_grad(set_to_none=True)
    x, y, _ = net.target_loss(rows, eps)
    q1, q2 = net.q(x[:, : sac.STATE], x[:, sac.A : sac.R])
    loss = net.loss(q1, q2, y)
    loss.backward()
    norm = torch.nn.utils.clip_grad_norm_(net.params[1], 10.0)
    opt.step()
    with torch.no_grad():
        torch._foreach_lerp_(list(net.target.parameters()), net.params[1], sac.TAU)
        return torch.stack(
            (loss, norm, q1.abs().max(), (q1 - y).abs().mean(), (q1 - q2).abs().mean())
        )


def preheat(net, replay, out):
    # Initialize the value intercept from the new data, never from another critic.
    with torch.no_grad():
        rewards = replay.data[: replay.count, sac.R]
        end = replay.data[: replay.count, sac.R + 1]
        prior = rewards.mean() / (1 - sac.GAMMA * (end <= 1).float().mean())
        for q in (net.q, net.target):
            for head in (q.one, q.two):
                head[-1].bias.copy_(prior)
    net.lr[1] = 3e-4
    log = []
    g = torch.cuda.CUDAGraph()
    for i in range(12000):
        data = replay.draw(SIZE)
        noise = torch.randn(net.draws, SIZE, 2, device="cuda")
        if i < 3:
            v = q_step(net, data, noise)
        else:
            if i == 3:
                gx, ge = torch.empty_like(data), torch.empty_like(noise)
                with torch.cuda.graph(g):
                    gv = q_step(net, gx, ge)
            gx.copy_(data)
            ge.copy_(noise)
            g.replay()
            v = gv
        if i % 100 == 0 or i == 11999:
            if not torch.isfinite(v).all().item() or v[2].item() > 1000:
                raise FloatingPointError("Q diverged during preheat")
            log.append(
                dict(
                    step=i + 1,
                    prior=prior.item(),
                    **dict(zip(("loss", "grad", "qmax", "td", "gap"), v.tolist(), strict=True)),
                )
            )
    save(out / "preheat.tsv", log)


@torch.no_grad()
def validate(net, start, out):
    # Action probes on separate, generated training lanes. Perturb a single
    # common action, then use the same deterministic policy for 1.28 seconds.
    results = []
    for bank in (80, 81, 82):
        specs = plan(start, bank)
        ss = [
            s
            for s in specs
            if s["task"] == "slope_stop"
            or (s["group"] == "park" and s["task"] == "hold")
            or s["group"] == "script"
        ]
        for when in (250, 900):
            subset = [s for s in ss if when < 700 or s["seconds"] >= 40]
            branches = []
            for delta in (-0.02, 0.02):
                # A constant sampling scale produces the specified perturbation
                # without modifying any network output or subsequent action.
                x = np.zeros((len(subset), when + 64, 4), "f")
                x[:, when, 0] = delta / 0.02
                bounds = np.full(8, np.log(0.02), "f")
                rows, ext = sac.sample(Sampler(subset), net.actor.native(), x, bounds)
                obs = inputs(rows)
                assert (
                    np.max(np.abs(obs["action"][:, when, 0] - obs["mean"][:, when, 0] - delta))
                    < 1e-5
                )
                z = pack(rows, ext, -1).reshape(len(subset), when + 64, -1)[:, when:]
                part = torch.as_tensor(z[:, 0], device="cuda")
                q = (
                    torch.minimum(*net.q(part[:, : sac.STATE], part[:, sac.A : sac.R]))
                    .cpu()
                    .numpy()
                )
                live = (metrics(rows)["episode"][:, -1] == 0) & (z[:, :, sac.R + 1] == 0).all(1)
                branches.append((q, z[:, :, sac.R] @ sac.GAMMA ** np.arange(64), live))
            for i, s in enumerate(subset):
                a, b = branches
                results.append(
                    {
                        "task": s["task"],
                        "kind": s["kind"],
                        "seed": s["seed"],
                        "tick": when,
                        "valid": int(a[2][i] and b[2][i]),
                        "q": float(a[0][i]),
                        "dq": b[0][i] - a[0][i],
                        "dr": b[1][i] - a[1][i],
                    }
                )
    save(out / "probe.tsv", results)
    assert np.isfinite([r["q"] for r in results]).all()


def warm(out, start):
    out.mkdir()
    init(seed(start))
    rng = np.random.default_rng(seed(start))
    net = FineTune()
    net.start(start)
    replay = v8r.Replay(CAPACITY)
    ema = net.actor.export()
    np.testing.assert_array_equal(ema[: len(parent(start))], parent(start))
    log = []
    t = clock()
    for i in range(1, WARM + 1):
        if i % 50 == 1:
            specs = plan(start, (i - 1) // 50)
            pool = Sampler(specs)
            (out / f"bank-{i:04d}.json").write_text(json.dumps(specs))
        data, row = collect(pool, net, rng, i)
        replay.add(data)
        log.append(row)
    save(out / "pool.tsv", log)
    sampled = clock()
    preheat(net, replay, out)
    elapsed = clock() - sampled
    np.testing.assert_array_equal(net.actor.export(), ema)
    snapshot(
        out / "warm.pt",
        net,
        replay,
        ema,
        rng,
        "warm",
        WARM,
        start=start,
        sample_s=sampled - t,
        learn_s=elapsed,
    )
    print({"count": replay.count, "sample_s": sampled - t, "learn_s": elapsed}, flush=True)
    validate(net, start, out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("--start", type=int, choices=(6700, 8050), default=8050)
    args = parser.parse_args()
    warm(args.out, args.start)
