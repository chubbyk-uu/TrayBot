"""RL-2R 纯 SAC 托盘分支微调：冻结 r4-200 底盘，从纯 SAC 1700 起步，2M 大回放池 + 10 批换组覆盖全 16 组混合课程。"""

import argparse
import json
import math
import time
from copy import deepcopy
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
import v8_tray as tr
from rl1_course import HORIZON, LANES, mixed_bank
from rl1_tune import gauss_kl
from rl2_tray_train import (
    CHASSIS_PATH,
    eval_arena,
    eval_legacy,
    monitor_arena_cases,
    pack_rl2,
    record_jsonl,
)
from torch import nn
from v7 import init
from v8_archive import save
from v76pure_sample import TRAY, Sampler, inputs as row_inputs, metrics

clock = time.monotonic

SEED = 2_143_000_000
INIT_TRAY = Path("reference/rl-v84/pad/ema-1700.npy")
# 2M capacity (~325 batches) with 10 batches/bank = 160 batches per full 16-bank cycle,
# guaranteeing ALL 12 arena banks + ALL 4 foundation banks stay in the buffer simultaneously!
CAPACITY = 2_000_000
BANK_SMALL = 10
SIZE = 1024
UPDATES = 48
QUIET = (0.0020, 0.0020, 0.009, 0.009)
DRIVE = (0.0070, 0.0070, 0.032, 0.032)
BOUNDS = np.r_[np.log(QUIET), np.log(DRIVE)].astype("f")


class RL2TuneSAC(tr.SAC):
    def __init__(self, init_tray_weights, device="cuda", graph=True):
        super().__init__(norm=True, device=device, graph=graph)
        d_vec = torch.from_numpy(init_tray_weights[:TRAY].astype(np.float32)).to(device)
        p_vec = torch.from_numpy(init_tray_weights[TRAY:].astype(np.float32)).to(device)
        nn.utils.vector_to_parameters(d_vec, self.actor.drive.net.parameters())
        nn.utils.vector_to_parameters(p_vec, self.actor.park.net.parameters())
        np.testing.assert_array_equal(self.actor.native()[0], init_tray_weights)
        self.b.copy_(torch.from_numpy(BOUNDS).to(device))
        self.origin = deepcopy(self.actor).requires_grad_(False)
        self.before = deepcopy(self.actor).requires_grad_(False)
        self.step_kl = torch.tensor(0.20, device=device)
        self.park_kl = torch.tensor(0.30, device=device)

    def policy_loss(self, state, g, mu, ls, objective):
        x = state[:, : self.obs]
        with torch.no_grad():
            old_mu, old_ls = self.before.parameters_at(x, g, self.b)
            orig_mu, orig_ls = self.origin.parameters_at(x, g, self.b)
        kl_step = gauss_kl(mu, ls, old_mu, old_ls)
        # Anchor parked/quiet branch (x[199] > 0.5 or g < 0.05) to protect 18/18 parking.
        park_mask = torch.maximum((x[:, 199] > 0.5).float(), 1.0 - g)
        kl_park = park_mask * gauss_kl(mu, ls, orig_mu, orig_ls)
        return (objective + self.step_kl * kl_step + self.park_kl * kl_park).mean()

    def schedule(self, batch, total=1200):
        self.before.load_state_dict(self.actor.state_dict())
        t = min(1.0, max(0.0, (batch - 1) / max(1, total - 1)))
        f = 0.5 * (1.0 + math.cos(math.pi * t))
        actor_lr = 1.0e-5 + 2.0e-5 * f
        critic_lr = 1.5e-4 + 1.0e-4 * f
        alpha_lr = 3.0e-5 + 3.0e-5 * f
        self.lr.copy_(torch.tensor([actor_lr, critic_lr, alpha_lr], device=self.lr.device))
        self.step_kl.fill_(0.10 + 0.12 * f)


def tray_q_step(net, rows, eps):
    opt = net.optim[1]
    opt.zero_grad(set_to_none=True)
    x, y, _ = net.target_loss(rows, eps)
    q1, q2 = net.q(x[:, : tr.STATE], x[:, tr.A : tr.R])
    loss = net.loss(q1, q2, y)
    loss.backward()
    norm = torch.nn.utils.clip_grad_norm_(net.params[1], 10.0)
    opt.step()
    with torch.no_grad():
        torch._foreach_lerp_(list(net.target.parameters()), net.params[1], sac.TAU)
        return torch.stack(
            (loss, norm, q1.abs().max(), (q1 - y).abs().mean(), (q1 - q2).abs().mean())
        )


def preheat_tray_q(net, replay, steps, out):
    with torch.no_grad():
        rewards = replay.data[: replay.count, tr.R]
        end = replay.data[: replay.count, tr.R + 1]
        prior = rewards.mean() / (1.0 - sac.GAMMA * (end <= 1).float().mean())
        for q in (net.q, net.target):
            for head in (q.one, q.two):
                head[-1].bias.copy_(prior)
    net.lr[1] = 2.5e-4
    g = torch.cuda.CUDAGraph()
    log = []
    for i in range(steps):
        data = replay.draw(SIZE)
        noise = torch.randn(net.draws, SIZE, 2, device="cuda")
        if i < 3:
            v = tray_q_step(net, data, noise)
        else:
            if i == 3:
                gx, ge = torch.empty_like(data), torch.empty_like(noise)
                with torch.cuda.graph(g):
                    gv = tray_q_step(net, gx, ge)
            gx.copy_(data)
            ge.copy_(noise)
            g.replay()
            v = gv
        if i % 500 == 0 or i == steps - 1:
            if not torch.isfinite(v).all().item() or v[2].item() > 1500.0:
                raise FloatingPointError(f"Tray Q diverged at step {i}: {v.tolist()}")
            log.append(
                dict(
                    step=i + 1,
                    prior=float(prior),
                    **dict(zip(("loss", "grad", "qmax", "td", "gap"), v.tolist(), strict=True)),
                )
            )
    save(out / "preheat.tsv", log)
    print(f"Tray Q preheat done ({steps} steps): last={log[-1]}", flush=True)


def run(out: Path, total: int, warm_per_bank: int, preheat_steps: int, check_every: int, smoke: bool):
    start = clock()
    seed = SEED + int(smoke) * 100_000
    init(seed)
    rng = np.random.default_rng(seed)
    out.mkdir(parents=True, exist_ok=True)

    drive = np.load(CHASSIS_PATH).astype(np.float32)
    drive_copy = drive.copy()
    init_tray = np.load(INIT_TRAY).astype(np.float32)
    net = RL2TuneSAC(init_tray)
    replay = tr.Replay(CAPACITY)
    ema = init_tray.copy()
    arena_specs = monitor_arena_cases()
    print(f"RL-2R tray tune: chassis={CHASSIS_PATH}, init={INIT_TRAY}, total={total}, "
          f"cap={CAPACITY}, bank_batches={BANK_SMALL}, monitor={len(arena_specs)}, smoke={smoke}", flush=True)

    # Batch 0 baseline
    t0 = clock()
    ar0, _ = eval_arena(drive, ema, arena_specs)
    lg0 = eval_legacy(drive, ema, full=not smoke)
    rep0 = dict(batch=0, elapsed=0.0, eval_s=round(clock() - t0, 1), **ar0, **lg0)
    print("BATCH 0 BASELINE:", json.dumps(rep0, default=lambda v: v.item() if hasattr(v, "item") else float(v)), flush=True)
    reports = [rep0]
    save(out / "reports.tsv", reports)

    # Phase 1: Warmup across ALL 16 banks (12 arena + 4 foundation)
    tw = clock()
    weights = net.actor.native()
    wb = 0
    for b in range(16):
        specs = mixed_bank(b, fixed=False, level=1.0)
        pool = Sampler(specs)
        for k in range(warm_per_bank):
            wb += 1
            noise = rng.standard_normal((LANES, HORIZON, 4), dtype="f")
            rows, extra = sac.sample(pool, weights, noise, BOUNDS, bank_end=(k == warm_per_bank - 1), frozen=drive)
            if not np.isfinite(rows).all():
                raise FloatingPointError("nonfinite warmup rollout")
            x = row_inputs(rows)
            np.testing.assert_array_equal(x["action"][..., :2], x["mean"][..., :2])
            replay.add(pack_rl2(rows, extra, wb))
    torch.cuda.synchronize()
    print(f"Warmup collected {replay.count} steps ({wb} batches across 16 banks) in {clock()-tw:.1f}s", flush=True)

    preheat_tray_q(net, replay, preheat_steps, out)

    # Phase 2: Fine-tune cycling all 16 banks every 160 batches (BANK_SMALL=10)
    best_key = (int(rep0["park"] >= 17), rep0["line"], rep0["live"], rep0["sw_line"], -rep0["roll_sat_n"], -rep0["ball_rms"])
    best_batch = 0
    np.save(out / "best_ema.npy", ema)
    stale = 0
    pool = None

    for j in range(1, total + 1):
        if (j - 1) % BANK_SMALL == 0:
            bank_idx = 16 + (j - 1) // BANK_SMALL
            specs = mixed_bank(bank_idx, fixed=False, level=1.0)
            pool = Sampler(specs)
        net.schedule(j, total=total)
        t_s = clock()
        noise = rng.standard_normal((LANES, HORIZON, 4), dtype="f")
        rows, extra = sac.sample(pool, net.actor.native(), noise, BOUNDS, bank_end=(j % BANK_SMALL == 0), frozen=drive)
        t_c = clock()
        if not np.isfinite(rows).all():
            raise FloatingPointError(f"nonfinite rollout at batch {j}")
        x, m = row_inputs(rows), metrics(rows)
        np.testing.assert_array_equal(x["action"][..., :2], x["mean"][..., :2])
        if smoke:
            np.testing.assert_array_equal(drive, drive_copy)
        data = pack_rl2(rows, extra, j)
        replay.add(data)
        log = net.update(replay, j, UPDATES, SIZE)
        t_u = clock()
        weights = net.actor.native()
        if not all(np.isfinite(a).all() for a in weights) or log.get("q_abs_max", 0.0) > 1500.0:
            raise FloatingPointError(f"unsafe update at batch {j}: q_abs_max={log.get('q_abs_max')}")
        ema += (weights[0] - ema) * sac.EMA

        row = dict(
            batch=j,
            elapsed=round(t_u - start, 1),
            sample_s=round(t_c - t_s, 3),
            learn_s=round(t_u - t_c, 3),
            reward=round(float(data[:, tr.R].mean()), 4),
            fail=int((m["end"] > 1).sum()),
            ball_mm=round(float(1000 * m["ball_rms"].mean()), 2),
            by_out=round(float(m["by_outward"].mean()), 4),
            roll_sat=round(float(m["roll_sat"].mean()), 4),
            dnorm=round(float(np.linalg.norm(ema - init_tray)), 3),
            **{k: round(float(v), 5) for k, v in log.items()},
        )
        record_jsonl(out / "updates.jsonl", row)

        if j % 50 == 0 or j == total:
            np.save(out / f"ema-{j:04d}.npy", ema)
            print(
                f"batch {j:4d}/{total} ({row['elapsed']:5.1f}s): fail={row['fail']:2d} r={row['reward']:.3f} "
                f"ball={row['ball_mm']:5.1f}mm rsat={row['roll_sat']:.4f} q={row['q']:.1f} "
                f"qloss={row['q_loss']:.3f} aclip={row['actor_clip']:.2f} dnorm={row['dnorm']:.2f}",
                flush=True,
            )

        if j % check_every == 0 or j == total:
            t_e = clock()
            full_leg = (not smoke) and (j % (2 * check_every) == 0 or j == total)
            ar, _ = eval_arena(drive, ema, arena_specs)
            lg = eval_legacy(drive, ema, full=full_leg)
            rep = dict(batch=j, elapsed=row["elapsed"], eval_s=round(clock() - t_e, 1), **ar, **lg)
            reports.append(rep)
            save(out / "reports.tsv", reports)
            print(f"CHECK {j:4d}:", json.dumps(rep, default=lambda v: v.item() if hasattr(v, "item") else float(v)), flush=True)

            safe = rep["park"] >= 17 and rep["restart"] >= 5 and (not full_leg or (rep["flat"] >= 67 and rep["stand"] >= 23))
            cur_key = (int(safe), rep["line"], rep["live"], rep["sw_line"], -rep["roll_sat_n"], -rep["ball_rms"])
            if cur_key > best_key:
                best_key = cur_key
                best_batch = j
                stale = 0
                np.save(out / "best_ema.npy", ema)
            else:
                stale += 1

            if not smoke and j >= 600 and (rep["park"] < 15 or rep["live"] < rep0["live"] - 25):
                print(f"EARLY STOP at batch {j}: regression", flush=True)
                (out / "stop.json").write_text(json.dumps({"batch": j, "reason": "regression", "best_batch": best_batch}))
                break
            if not smoke and j >= 800 and stale >= 3:
                print(f"EARLY STOP at batch {j}: 3 checks without improvement (best={best_batch})", flush=True)
                (out / "stop.json").write_text(json.dumps({"batch": j, "reason": "plateau", "best_batch": best_batch}))
                break

    np.save(out / "last.npy", ema)
    if not (out / "stop.json").exists():
        (out / "stop.json").write_text(json.dumps({"batch": j, "reason": "budget", "best_batch": best_batch}))
    print(f"RL-2R FINISHED: batch={j}, best_batch={best_batch}, best_key={best_key}", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--total", type=int, default=1200)
    p.add_argument("--warm-per-bank", type=int, default=4)
    p.add_argument("--preheat", type=int, default=8000)
    p.add_argument("--check-every", type=int, default=200)
    p.add_argument("--smoke", action="store_true")
    a = p.parse_args()
    if a.smoke:
        run(a.out, total=10, warm_per_bank=1, preheat_steps=200, check_every=10, smoke=True)
    else:
        run(a.out, total=a.total, warm_per_bank=a.warm_per_bank, preheat_steps=a.preheat,
            check_every=a.check_every, smoke=False)
