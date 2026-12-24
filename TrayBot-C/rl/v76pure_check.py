"""单批、无权重输出的训练前自检。成本测试不续训，不选择策略。"""

import sys
import time
from pathlib import Path

import numpy as np
import torch
from cuda_batch import CudaBackward
from test_v76pure import plane
from torch import nn
from v7 import gae, init, logprob, mlp
from v76 import Actor, clipped
from v76pure_audit import table
from v76pure_course import plan
from v76pure_ppo import guarded_step
from v76pure_reward import score, terms
from v76pure_sample import (
    EMPTY,
    STATE,
    TRAY,
    Sampler,
    exploration_scale,
    exploration_std,
    inputs,
    metrics,
)

SEED = 1650100000


def reward_check():
    # Perturb one recorded component at a time. Do not present these
    # counterfactuals as physically rolled out trajectories.
    w = np.load("reference/rl-v76/r-flat/ema.npy")
    fixed = Sampler([plane(speed=3.0, seconds=16)]).collect(w, count=800)[0]
    still = Sampler([plane(fixed=False)]).collect(w, np.zeros(TRAY, "f"), count=30)[0]
    assert metrics(still)["parked"][-1] and not metrics(still)["end"].any()
    assert metrics(fixed)["end"][-1] == 1
    r = []

    def sweep(name, rows, free, keys, values):
        scores = []
        for v in values:
            a = rows.copy()
            for key in keys:
                metrics(a)[key][:] = v
            b = score(a, free)
            scores.append(float(b.mean()))
            r.append({"item": name, "value": v, "mean_reward": scores[-1]})
        assert np.all(np.diff(scores) < 0), (name, scores)

    sweep("speed", fixed[100:250], False, ["ev"], [0, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 3.0])
    sweep("turn", fixed, False, ["ew"], [0, 0.05, 0.1, 0.6, 2.0])
    sweep("detour", fixed, False, ["cross"], [0, 0.05, 0.2, 0.5])
    sweep("wheel_slew", fixed, False, ["slew"], [0, 0.02, 0.3])
    sweep(
        "ball", still, True, ["ball", "ball_rms", "ball_peak"],
        [0, 0.003, 0.03, 0.035, 0.04, 0.07, 0.10, 0.11, 0.17]
    )
    sweep("peak_only", still, True, ["ball_peak"], [0.035, 0.07, 0.10, 0.11, 0.17])
    sweep("outward", still, True, ["outward"], [0, 0.02, 0.10, 0.20, 0.45])
    for sign in [-1, 1]:
        sweep("park", still[-10:], True, ["park_dx"], np.array([0, 0.005, 0.01, 0.05]) * sign)
    sweep("settled_rate", still[-10:], True, ["joint_rate"], [0, 0.02, 0.10])
    sweep("tray_slew", still[-10:], True, ["tray_slew"], [0, 0.004, 0.12])
    # A one-second correction from 30 mm to the origin costs velocity error.
    # Compare a held offset, symmetric recovery and motion in the wrong direction.
    for sign in [-1, 1]:
        values = []
        for factor in (0, 1, 2):
            seq = still[-1:].repeat(100, axis=0)
            m = metrics(seq)
            m["ev"][:50] = 0.03 * abs(factor - 1)
            m["ev"][50:] = 0.0
            m["park_dx"][:] = sign * 0.03 * (1 + (factor - 1) * np.minimum(np.arange(100) / 50, 1))
            mean = float(score(seq, True).mean())
            values.append(mean)
            r.append({"item": "recover_30mm", "value": sign * factor, "mean_reward": mean})
        assert values[0] > values[1] > values[2]
    # Do not let an inversion of the two manual references pass unnoticed.
    for a, free in [(fixed, False), (still, True)]:
        b = a.copy()
        metrics(b)["raw_ev"][:] = 2
        metrics(b)["raw_ew"][:] = 2
        np.testing.assert_array_equal(score(a, free), score(b, free))
        m = metrics(b)
        m["dt"][:] = 0.01
        np.testing.assert_allclose(score(b, free), 0.5 * score(a, free))
        m["end"][:] = 1
        np.testing.assert_allclose(score(b, free), 0.5 * score(a, free))
        m["end"][:] = 2
        np.testing.assert_allclose(score(b, free), 0.5 * score(a, free) - 11.0)
        assert (score(a, free) > 0).all() and (score(b, free) < 0).all()
    return r


def ball_check():
    """Rescore identical free-ball transitions, without changing the policy."""
    w = np.load("reference/rl-v76/r-flat/ema.npy")
    result = []
    for half in (False, True):
        cases = [
            plane(fixed=False, half=half, seconds=16, **kw)
            for kw in (dict(speed=3.0), dict(push=[0.45, 0], onset_ms=3000),
                       dict(push=[-0.45, 0], onset_ms=3000))
        ]
        samples = Sampler(cases).collect(w, np.zeros(TRAY, "f"), count=800)
        for task, x in zip(("launch", "push", "pull"), samples, strict=True):
            n = int(np.flatnonzero(metrics(x)["end"])[0]) + 1
            m = metrics(x[:n])
            parts = terms(m, True)
            # Original position score on the end sample vs the new interval RMS.
            old = terms(dict(m, ball_rms=m["ball"]), True)["ball"]
            rms = parts["ball"]
            radial = rms + parts["outward"]
            total = radial + parts["excess"]
            assert np.all(total <= radial) and np.all(radial <= rms)
            assert np.all(parts["excess"][m["ball_peak"] <= 0.035] == 0)
            assert (m["outward"] > 0).any() and (m["ball_peak"] > 0.1).any()
            if task != "launch":
                assert (m["push"] * m["parked"]).any()
            for name, subset in (
                ("all", np.ones(n, dtype=bool)),
                ("35-100", (m["ball_peak"] > 0.035) & (m["ball_peak"] <= 0.1)),
                ("over100", m["ball_peak"] > 0.1),
            ):
                weights = m["dt"] * subset
                assert weights.sum() > 0
                result.append(dict(
                    task=task, half=half, band_mm=name, seconds=weights.sum(),
                    end=int(m["end"][-1]), peak_mm=m["ball_peak"].max() * 1000,
                    previous=np.average(old, weights=weights),
                    interval=np.average(rms, weights=weights),
                    with_outward=np.average(radial, weights=weights),
                    with_peak_cost=np.average(total, weights=weights),
                ))
    return result


def recovery():
    # Fixed-ball probe. The historical model is never used by the optimizer.
    w = np.load("reference/rl-v76/r-flat/ema.npy")
    specs = [
        plane(
            push=[f, 0],
            onset_ms=3000,
            seconds=16,
            height=h,
            half=half,
            mode=mode,
            seed=SEED + 10 * i + j,
        )
        for half in (False, True)
        for i, h in enumerate(range(630, 1031, 100))
        for j, mode in enumerate(["fixed_mass", "linear_density"])
        for f in (-0.45, 0.0, 0.45)
    ]
    rows = []
    for start in range(0, len(specs), 30):
        cases = specs[start : start + 30]
        samples = Sampler(cases).collect(w, count=800)
        for s, x in zip(cases, samples, strict=True):
            m = metrics(x)
            j = int(np.flatnonzero(m["end"])[0]) + 1
            assert j > 150 and m["parked"][149]
            after = m["x"][150:j] - m["x"][149]
            if not s["push"][0]:
                assert not m["push"].any()
            else:
                assert m["push"][150] and not m["push"][149]
            mm = 1000 * m["park_dx"][:j]
            rows.append(
                {
                    "half": s["half"],
                    "height": s["height"],
                    "mode": s["mode"],
                    "push_ns": s["push"][0],
                    "end": int(m["end"][j - 1]),
                    "locked": int(m["parked"][:j].sum()),
                    "before_mm": mm[149],
                    "peak_after_mm": max(abs(after)) * 1000,
                    "after_1s_mm": mm[min(j - 1, 199)],
                    "end_mm": mm[-1],
                    "encoder_mm": m["drift"][j - 1] * 1000,
                    "within10": int(j == 800 and abs(mm[-1]) < 10),
                }
            )
    return rows


def cold_actor(tray=False):
    net = Actor(tray).cuda()
    nn.init.orthogonal_(net.net[-1].weight, 0.01)
    nn.init.zeros_(net.net[-1].bias)
    return net


def cold_parking():
    init(SEED)
    actor = cold_actor()
    w = actor.export()
    specs = [
        s for bank in range(5) for s in plan("1a", bank, 0.0, 9)
        if s["group"] == "park" and s["task"] != "restart"
    ]
    noise = np.random.default_rng(SEED).standard_normal((len(specs), 128, 4), dtype="f")
    noise[..., 2:] = 0
    noise[..., :2] *= actor.log_std.detach().exp().cpu().numpy()
    result = []
    for factor in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.04):
        masks = []
        for k in range(0, len(specs), 30):
            part = specs[k : k + 30]
            b = Sampler(part).collect(w, noise=noise[k : k + 30] * exploration_scale(part, factor))
            masks.append(metrics(b))
        lock = np.concatenate([m["parked"] for m in masks])
        result.append(
            {
                "factor": factor,
                "latched": int(lock.any(1).sum()),
                "locked_steps": int(lock.sum()),
                "designs": len(
                    {
                        (s["height"], s["mode"])
                        for s, seen in zip(specs, lock.any(1), strict=True)
                        if seen
                    }
                ),
                "failures": sum(int((m["end"] > 1).sum()) for m in masks),
            }
        )
    return result


def moving_observations():
    # An old R run supplies only held-out inputs for a sensitivity check.
    # It cannot contribute actions, labels, advantages or optimizer gradients.
    cases = [
        plane(height=h, mode=mode, speed=3.0, yaw=direction * 0.6, maneuver="turn", seconds=16)
        for h in range(630, 1031, 100)
        for mode in ("fixed_mass", "linear_density")
        for direction in (1, -1)
    ]
    x = Sampler(cases).collect(np.load("reference/rl-v76/r-flat/ema.npy"), count=800)
    m = metrics(x)
    driving = (m["episode"] == 0) & (m["v"] > 2.5) & (abs(m["yaw"]) > 0.4)
    assert driving.any(axis=1).all()
    return torch.tensor(inputs(x)["chassis"][driving], device="cuda")


def benchmark(stage, moving, uniform=False, *, wheels=None, park_floor=0.010, drive_lr=None):
    init(SEED)
    rng = np.random.default_rng(SEED)
    free = stage.startswith("2") or stage == "3"
    active = [not stage.startswith("2"), free]
    actors = [cold_actor(), cold_actor(True)]
    c, t = actors
    if wheels is not None:
        with torch.no_grad():
            c.log_std.copy_(torch.tensor(wheels, device="cuda").log())
    if not active[0]:
        c.requires_grad_(False)
    specs = plan(stage, 0, level=0.0 if stage == "1a" else 1.0, stream=9)
    scale = exploration_scale(specs, tray=1 / 16 if uniform else 1.0)
    then = time.monotonic()
    pool = Sampler(specs)
    setup = time.monotonic() - then
    def std(actor, factors):
        return exploration_std(actor, factors, wheels=actor is c, park_floor=park_floor)

    sigma = np.zeros_like(scale)
    for i, actor in enumerate(actors):
        if active[i]:
            sl = slice(2 * i, 2 * i + 2)
            factors = torch.as_tensor(scale[..., sl], device="cuda")
            sigma[..., sl] = std(actor, factors).detach().cpu().numpy()
    # No previously trained weights are loaded. Report what a cold start sees.
    wc = c.export()
    wt = t.export() if free else EMPTY

    def collect():
        noise = rng.standard_normal((48, 128, 4), dtype="f") * sigma
        return pool.collect(wc, wt, noise=noise)

    collect()
    times = []
    for _ in range(4):
        then = time.monotonic()
        rows = collect()
        times.append(time.monotonic() - then)
    m = metrics(rows)
    assert np.isfinite(rows).all()
    assert np.all(m["ticks"][m["end"] <= 1] == 10)
    x = inputs(rows)
    assert (m["wheel_peak"] <= 8).all() and (m["deck_peak"] <= 4).all()
    masks = [
        np.ones_like(m["v"], dtype=bool),
        m["parked"] > 0.5,
        (m["raw_v"] != 0) | (m["raw_w"] != 0),
        np.broadcast_to(scale[..., 0] < 1, m["v"].shape),
        np.broadcast_to([[s["task"] == "restart"] for s in specs], m["v"].shape),
    ]

    def tensor(y):
        return torch.as_tensor(np.ascontiguousarray(y), device="cuda").reshape(6144, -1)

    factor = tensor(np.broadcast_to(scale, (48, 128, 4)))
    state, following = tensor(x["state"]), tensor(x["following"])
    critic = mlp([STATE, 512, 256, 128, 1]).cuda()
    with torch.no_grad():
        a, target = gae(
            score(rows, free),
            m["end"],
            critic(state).view(48, 128).cpu().numpy(),
            critic(following).view(48, 128).cpu().numpy(),
        )
    advantage = tensor((a - a.mean()) / (a.std() + 1e-8)).flatten()
    returns = tensor(target).flatten()
    data = []
    behavior_params = []
    params = []
    opts = []
    diagnostics = []
    for j, (run, actor) in enumerate(zip(active, actors, strict=True)):
        if not run:
            if j == 0:
                np.testing.assert_array_equal(x["mean"][..., :2], x["action"][..., :2])
            continue
        obs = tensor(x[("chassis", "tray")[j]])
        sl = slice(j * 2, j * 2 + 2)
        mu, raw = tensor(x["mean"][..., sl]), tensor(x["action"][..., sl])
        scale_t = factor[:, sl]
        behavior = tensor(np.broadcast_to(sigma[..., sl], (48, 128, 2)))
        behavior_params.append((mu, behavior))
        old = logprob(mu, raw, behavior)
        with torch.no_grad():
            new = actor(obs)
            mirrored = actor(obs[:, actor.perm] * actor.sign)
            torch.testing.assert_close(new, mirrored * actor.parity, atol=1e-6, rtol=0)
            err = (mu - new).abs().max().item()
            ratio_error = ((logprob(new, raw, std(actor, scale_t)) - old).exp() - 1).abs().max().item()
            assert err < 2e-5 and ratio_error < 2e-4
        data.extend((obs, raw, old, scale_t))
        params.append(list(actor.parameters()))
        chassis_lr = drive_lr or (3e-4 if uniform else 2e-4)
        lr = {
            "1a": chassis_lr,
            "1b": chassis_lr / 3,
            "2a": 1e-4,
            "2b": 1e-4 / 3,
            "3": 2e-5 if j == 0 else 1e-4,
        }[stage]
        opts.append(torch.optim.Adam(params[-1], lr=lr, fused=True, eps=1e-5))
        diagnostics.append(
            {
                "stage": stage,
                "actor": ("chassis", "tray")[j],
                "mean_error": err,
                "ratio_error": ratio_error,
                "lr": lr,
            }
        )
        if j:
            actor(obs).sum().backward()
            assert all(p.grad is None for p in c.parameters())
            actor.zero_grad(set_to_none=True)
    params.append(list(critic.parameters()))
    opts.append(torch.optim.Adam(params[-1], lr=0.001, fused=True, eps=1e-5))
    batch = (state, returns, advantage, *data)
    nets = [net for net, enabled in zip(actors, active, strict=True) if enabled]

    def backward(state, returns, advantage, *data):
        for opt in opts:
            opt.zero_grad(set_to_none=True)
        loss = nn.functional.smooth_l1_loss(critic(state).flatten(), returns)
        for i, actor in enumerate(nets):
            obs, action, old, scale_input = data[4 * i : 4 * i + 4]
            lp = logprob(actor(obs), action, std(actor, scale_input))
            loss = loss + clipped(lp, old, advantage)[0]
        loss.backward()
        return torch.stack([nn.utils.clip_grad_norm_(group, 1.0) for group in params])

    eager = backward(*batch)
    graph = CudaBackward(backward, [p for g in params for p in g], batch)
    norm = graph.replay(batch)
    torch.testing.assert_close(norm, eager, rtol=1e-4, atol=1e-5)
    assert torch.isfinite(norm).all() and (norm > 0).all()
    torch.cuda.synchronize()
    start = time.monotonic()
    for _ in range(20):
        graph.replay(batch)
    torch.cuda.synchronize()
    backward_ms = (time.monotonic() - start) * 50
    # One disposable, independently clipped update per head. No return to
    # the environment, persistent optimizer, checkpoint, or training log.
    with torch.no_grad():
        previous_mean = c(moving)
        normal = torch.ones_like(c.log_std)
        previous_std = std(c, normal)
    before = [p.detach().clone() for g in params for p in g]
    then = time.monotonic()
    groups = [tensor(mask).flatten() for mask in masks]
    for i, actor in enumerate(nets):
        if uniform:
            opts[i].step()  # Deliberately unguarded, negative control only.
            continue
        obs, raw, _, scale_t = data[4 * i : 4 * i + 4]
        initial, final, halves = guarded_step(
            actor, opts[i], obs, raw, *behavior_params[i], scale_t, groups,
            wheels=actor is c, park_floor=park_floor,
        )
        diagnostics[i].update(proposed_max_kl=initial, accepted_max_kl=final, halves=halves)
    opts[-1].step()
    torch.cuda.synchronize()
    first_adam_ms = 1000 * (time.monotonic() - then)
    with torch.no_grad():
        for i, actor in enumerate(nets):
            obs, raw, old, scale_input = data[4 * i : 4 * i + 4]
            lp = logprob(actor(obs), raw, std(actor, scale_input))
            diagnostics[i]["held_turn_n"] = 0
            diagnostics[i]["held_turn_kl"] = ""
            if actor is c:
                current_std = std(c, normal)
                divergence = (
                    current_std.log()
                    - previous_std.log()
                    + (previous_std.square() + (previous_mean - c(moving)).square())
                    / (2 * current_std.square())
                    - 0.5
                )
                diagnostics[i]["held_turn_n"] = len(moving)
                diagnostics[i]["held_turn_kl"] = divergence.sum(-1).mean().item()
            kl = ((lp - old).expm1() - (lp - old)).reshape(48, 128).cpu().numpy()
            diagnostics[i].update(
                grad=norm[i].item(),
                critic_grad=norm[-1].item(),
                clip=float(((lp - old).exp().sub(1).abs() > 0.2).float().mean()),
            )
            for name, mask in zip(("all", "parked", "driving", "scaled", "restart"), masks, strict=True):
                diagnostics[i][name + "_kl"] = float(kl[mask].mean()) if mask.any() else ""
                diagnostics[i][name + "_n"] = int(mask.sum())
        if stage.startswith("2"):
            np.testing.assert_array_equal(wc, c.export())
        for param, initial in zip((p for g in params for p in g), before, strict=True):
            param.copy_(initial)
        np.testing.assert_array_equal(wc, c.export())
        if free:
            np.testing.assert_array_equal(wt, t.export())
    return {
        "stage": stage,
        "device": torch.cuda.get_device_name(),
        "setup_s": setup,
        "samples_s": 6144 / np.median(times),
        "batch_ms": 1000 * np.median(times),
        "graph_ms": backward_ms,
        "first_guarded_adam_ms": first_adam_ms,
        "ends": int((m["end"] > 1).sum()),
        "sat": float(m["sat"].mean()),
        "speed": float(m["ev"].mean()),
    }, diagnostics


def stress(moving):
    # Same cold weights, seed and LR. Change only wheel std and the floor.
    rows = []
    for wheels in [(0.19, 0.28), (0.06, 0.09), (0.012, 0.030)]:
        for floor in (0.0, 0.010):
            _, (row,) = benchmark("1a", moving, wheels=wheels, park_floor=floor)
            assert row["accepted_max_kl"] <= 0.005
            rows.append(dict(common=wheels[0], diff=wheels[1], floor=floor, **row))
        if wheels[0] == 0.19:
            assert rows[-1]["proposed_max_kl"] == rows[-2]["proposed_max_kl"]
    return rows


if __name__ == "__main__":
    out = Path(sys.argv[1])
    out.mkdir()
    table(out / "reward.tsv", reward_check())
    table(out / "ball.tsv", ball_check())
    table(out / "parking.tsv", recovery())
    table(out / "exploration.tsv", cold_parking())
    np.testing.assert_allclose(
        gae(
            np.array([[1.0, 2.0, 3.0]]),
            np.array([[0, 1, 2]]),
            np.zeros((1, 3)),
            np.full((1, 3), 4.0),
            gamma=0.5,
            lam=1,
        )[0],
        [[5, 4, 3]],
    )
    moving = moving_observations()
    table(out / "stress.tsv", stress(moving))
    times, diagnostics = [], []
    for stage in ("1a", "1b", "2a", "2b", "3"):
        timing, checks = benchmark(stage, moving)
        times.append(timing)
        diagnostics.extend(checks)
    comparison = []
    for stage in ("1a", "1b", "2a", "2b", "3"):
        _, checks = benchmark(stage, moving, True)
        comparison.extend(checks)
    table(out / "uniform.tsv", comparison)
    for row in diagnostics:
        limit = 0.005 if row["actor"] == "chassis" else 0.01
        assert max(row["all_kl"], row["parked_kl"] or 0, row["held_turn_kl"] or 0) < limit, row
    table(out / "timing.tsv", times)
    table(out / "step.tsv", diagnostics)
    print("checks passed", len(times), "batches", len(diagnostics), "actor probes")
