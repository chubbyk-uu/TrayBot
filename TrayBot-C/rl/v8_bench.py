"""对同一批随机初始化的底盘采样，比较均匀回放的更新频率与 LayerNorm。"""

import argparse
import gc
import math
import time
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
from v7 import init
from v8_course import SEED, plan
from v76pure_audit import table
from v76pure_sample import Sampler, inputs, metrics

PROBE = SEED + 100_000
CANDIDATES = [(6, 1024), (24, 1024), (48, 512), (48, 1024), (96, 512)]


def window_return(reward, end, cost, one_step, horizon):
    """超时用复位前的下一状态估值，失败只计当拍奖励。两者都不接下一局。"""
    if not 1 <= horizon <= reward.shape[1]:
        raise ValueError("invalid diagnostic horizon")
    n = reward.shape[1] - horizon + 1
    ret = one_step[:, horizon - 1 :]
    for j in range(horizon - 2, -1, -1):
        live = reward[:, j : j + n] + sac.GAMMA * (ret - cost[:, j + 1 : j + n + 1])
        ret = torch.where(end[:, j : j + n] == 0, live, one_step[:, j : j + n])
    return ret


@torch.no_grad()
def prediction(model, rows, extra, eps, horizon=16):
    # Conditioned on a genuine on-policy continuation. Bootstrap the frozen
    # target at the cutoff, never chain across a reset. H does not include a_t.
    device = model.b.device
    data = torch.from_numpy(sac.pack(rows, extra, 1)).to(device)
    s, a, end = data[:, : sac.STATE], data[:, sac.A : sac.R], data[:, sac.R + 1]
    q1, q2 = model.q(s, a)
    nxt = data[:, sac.STATE : sac.A]
    pi, lp, _, _ = model.actor.draw(nxt[:, : sac.OBS], data[:, sac.R + 3], model.b, eps)
    next_cost = model.entropy_cost(data[:, sac.R + 3], lp)
    t1, t2 = model.target(nxt, pi)
    y = sac.bootstrap(data[:, sac.R], end, torch.minimum(t1, t2), next_cost, 1.0)
    td = (q1 - y).abs()
    h = torch.as_tensor(inputs(rows)["action"][..., :2].reshape(-1, 2), device=device)
    mu, ls = model.actor.parameters_at(s[:, : sac.OBS], data[:, sac.R + 2], model.b)
    logp = sac.log_prob(h, mu, ls)
    shape = rows.shape[:2]
    n = shape[1] - horizon + 1
    r, done, old = [
        z.reshape(shape) for z in (data[:, sac.R], end, model.entropy_cost(data[:, sac.R + 2], logp))
    ]
    ret = window_return(r, done, old, y.reshape(shape), horizon)
    diff = q1.reshape(shape)[:, :n] - ret
    errors = torch.stack([q1.abs(), td, (q1 - q2).abs(), y.abs()]).float()
    pct = torch.quantile(errors, torch.tensor([0.5, 0.9, 0.99], device=device), dim=1)
    out = {
        f"{k}{p}": float(v)
        for p, vec in zip((50, 90, 99), pct.cpu())
        for k, v in zip(("absQ", "td", "gap", "target"), vec)
    }
    out.update(error16=float(diff.mean()), abs16=float(diff.abs().mean()))
    if not np.isfinite(list(out.values())).all():
        raise FloatingPointError("nonfinite n-step audit")
    return out


def graph_check(data, algorithm=sac):
    states, reports = [], []
    for capture in (False, True):
        init(PROBE)
        model = algorithm.SAC(graph=capture)
        torch.manual_seed(PROBE)
        replay = algorithm.Replay(20_000)
        replay.add(data)
        # Exercise changed learning rates and scheduled std bounds inside the same graph.
        stats = [model.update(replay, b, 4, 512) for b in (1, 2, 9750)]
        states.append(
            np.concatenate(
                [
                    torch.nn.utils.parameters_to_vector(p).detach().cpu().numpy()
                    for p in model.params + [list(model.target.parameters())]
                ]
            )
        )
        reports.append(np.array([list(s.values()) for s in stats]))
        assert model.updates == 12
        for lr, opt in zip(sac.rates(9750), model.optim):
            np.testing.assert_allclose(float(opt.param_groups[0]["lr"]), lr, rtol=1.0e-5)
    err = float(abs(states[0] - states[1]).max())
    print("eager-capture max parameter abs", err)
    np.testing.assert_allclose(states[0], states[1], atol=1.0e-5, rtol=1.0e-4)
    np.testing.assert_allclose(reports[0], reports[1], atol=1.0e-4, rtol=1.0e-4)


def bench(out):
    init(PROBE)
    torch.cuda.init()
    w = sac.Policy().native()
    rec = []
    pool = Sampler(plan(0, smoke=True))
    rng = np.random.default_rng(PROBE)
    t0 = time.monotonic()
    for j in range(12):
        data, s = sac.sample(pool, w, rng.standard_normal((48, 128, 4), dtype="f"), sac.bounds(1))
        rec.append(sac.pack(data, s, j + 1))
    sim = (time.monotonic() - t0) / len(rec)
    graph_check(rec[0])
    result = []
    for updates, size, norm in [(u, z, True) for u, z in CANDIDATES] + [
        (24, 1024, False),
        (48, 1024, False),
    ]:
        gc.collect()
        torch.cuda.empty_cache()
        torch.cuda.reset_peak_memory_stats()
        init(PROBE)
        replay = sac.Replay()
        agent = sac.SAC(norm=norm)
        assert np.array_equal(w[0], agent.actor.native()[0])
        torch.cuda.manual_seed(PROBE)
        reports = []
        timing = []
        for batch, x in enumerate(rec, 1):
            t = time.monotonic()
            replay.add(x)
            torch.cuda.synchronize()
            transfer = time.monotonic()
            report = agent.update(replay, batch, updates, size)
            learn = time.monotonic()
            weights = agent.actor.native()
            sync = time.monotonic()
            reports.append(report)
            timing.append([(transfer - t) * 1e3, (learn - transfer) * 1e3, (sync - learn) * 1e3])
        rng2 = np.random.default_rng(PROBE + 2)
        test = Sampler(plan(0, smoke=True))
        noise = rng2.standard_normal((48, 128, 4), dtype="f")
        rows, extra = sac.sample(test, weights, noise, sac.bounds(1))
        m = metrics(rows)
        stats = prediction(agent, rows, extra, torch.randn((6144, 2), device="cuda"))
        transfer, update, sync = np.median(timing[3:], axis=0)
        # Separate timing with no gradient update or buffer insertion.
        torch.cuda.synchronize()
        start = time.monotonic()
        for _ in range(200):
            replay.draw(size)
        torch.cuda.synchronize()
        draw_ms = (time.monotonic() - start) / 200 * 1000
        r = dict(
            norm=norm,
            updates=updates,
            size=size,
            utd=updates / 6144,
            reuse=size * updates / 6144,
            half_life=math.log(0.5) / math.log1p(-sac.TAU) / updates,
            sample_pack_ms=sim * 1e3,
            copy_ms=transfer,
            update_ms=update,
            sync_ms=sync,
            draw_ms=draw_ms,
            throughput=6144 / (sim + (transfer + update + sync) * 0.001),
            gpu_mb=torch.cuda.max_memory_allocated() / 2**20,
            mean_first_survival=np.mean((m["episode"] == 0).sum(1)) * 0.02,
            mean_saturation=float(m["sat"].mean()),
            terminations=int((m["end"] > 1).sum()),
            max_grad_q=max(x["q_grad"] for x in reports),
            max_grad_pi=max(x["actor_grad"] for x in reports),
            **stats,
            **report,
        )
        result.append(r)
        print(
            "utd",
            updates,
            size,
            norm,
            *[
                round(r[k], 4)
                for k in ("update_ms", "gap90", "td90", "abs16", "q_abs_max", "mean_first_survival")
            ],
        )
        del agent, replay
    table(out / "sweep.tsv", result)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    path = p.parse_args().out
    path.mkdir()
    bench(path)
