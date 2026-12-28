"""RL-1 SAC 8050 驾驶场+摆盘受控微调（上限 800 批，带 KL 防遗忘锚定与门控早停）。"""

import argparse
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
import v8r
from rl0_chassis import replay448_targets, run_trace, select_cases, swing_waveform
from rl1_course import BANK, HORIZON, LANES, mixed_bank
from rl1_reward import terms as rl1_terms
from torch import nn
from v7 import init
from v8_archive import save
from v8_screen import check as v8_check
from v8_stop import parent
from v8_stop_train import q_step
from v76pure_sample import Sampler, inputs, metrics

clock = time.monotonic

SEED = 2_141_000_000
SIZE = 1024
UPDATES = 48
CAPACITY = 1_048_576
QUIET = (0.004, 0.005, 0.012, 0.018)
DRIVE = (0.014, 0.022, 0.080, 0.115)
BOUNDS = np.r_[np.log(QUIET), np.log(DRIVE)].astype("f")


def pack_rl1(rows, extra, batch):
    """Same column layout as v8r.pack, using RL-1 reward (roll trend, wheel sat, yaw gradient)."""
    if extra.shape[-1] != 4:
        raise ValueError("fixed ball records only")
    m = metrics(rows)
    s, nxt, raw = sac.transition(rows, extra)
    p = rl1_terms(m, free=False)
    r = sum(p.values()) * (m["dt"] / 0.02) - 11.0 * (m["end"] > 1)
    out = np.empty((*r.shape, v8r.WIDTH), "f")
    out[..., : sac.STATE], out[..., sac.STATE : sac.A] = s, nxt
    out[..., sac.A : sac.R] = np.tanh(0.5 * raw)
    out[..., sac.R], out[..., sac.R + 1] = r, m["end"]
    out[..., sac.R + 2 : sac.R + 4] = extra[..., :2]
    out[..., sac.TAG] = batch
    out[..., sac.TAG + 1] = np.arange(len(rows))[:, None]
    for j, key in enumerate(("episode", "age", "dt", "parked"), 2):
        out[..., sac.TAG + j] = m[key]
    for j, key in enumerate(sac.LABELS, 6):
        out[..., sac.TAG + j] = p[key]
    x = inputs(rows)
    out[..., sac.PHYSICAL : sac.PHYSICAL + 2] = x["wheel"]
    out[..., sac.PHYSICAL + 2 : sac.WIDTH] = x["target"]
    raw_act, mean_act = (torch.from_numpy(x[k][..., :2]) for k in ("action", "mean"))
    lp = sac.log_prob(raw_act, mean_act, torch.from_numpy(extra[..., 2:4]).log())
    out[..., v8r.RAW : v8r.RAW + 2] = raw_act.numpy()
    out[..., v8r.RAW + 2] = lp.numpy()
    return out.reshape(-1, v8r.WIDTH)


def gauss_kl(mu, ls, ref_mu, ref_ls):
    return (
        ref_ls
        - ls
        + 0.5 * ((2 * (ls - ref_ls)).exp() + ((mu - ref_mu) * (-ref_ls).exp()).square() - 1.0)
    ).sum(-1)


class ArenaTuneSAC(v8r.SAC):
    def __init__(self, base_weights, device="cuda", graph=True):
        super().__init__(norm=True, device=device, graph=graph)
        vec = torch.from_numpy(base_weights.astype(np.float32)).to(device)
        nn.utils.vector_to_parameters(vec, self.actor.net.parameters())
        np.testing.assert_array_equal(self.actor.export(), base_weights)
        self.b.copy_(torch.from_numpy(BOUNDS).to(device))
        self.origin = deepcopy(self.actor).requires_grad_(False)
        self.before = deepcopy(self.actor).requires_grad_(False)
        self.step_kl = torch.tensor(0.18, device=device)
        self.quiet_kl = torch.tensor(0.25, device=device)
        self.base_kl = torch.tensor(0.0, device=device)

    def policy_loss(self, state, g, mu, ls, objective):
        x = state[:, : self.obs]
        with torch.no_grad():
            old_mu, old_ls = self.before.parameters_at(x, g, self.b)
            orig_mu, orig_ls = self.origin.parameters_at(x, g, self.b)
        kl_step = gauss_kl(mu, ls, old_mu, old_ls)
        kl_orig = gauss_kl(mu, ls, orig_mu, orig_ls)
        return (objective + self.step_kl * kl_step + (self.base_kl + self.quiet_kl * (1.0 - g)) * kl_orig).mean()

    def schedule(self, batch, total=800):
        self.before.load_state_dict(self.actor.state_dict())
        t = min(1.0, max(0.0, (batch - 1) / max(1, total - 1)))
        f = 0.5 * (1.0 + math.cos(math.pi * t))
        actor_lr = 0.8e-5 + 1.8e-5 * f
        critic_lr = 1.2e-4 + 1.2e-4 * f
        alpha_lr = 3.0e-5 + 3.0e-5 * f
        self.lr.copy_(torch.tensor([actor_lr, critic_lr, alpha_lr], device=self.lr.device))
        self.step_kl.fill_(0.12 + 0.10 * f)


def gate_cases():
    """68 high-signal cases targeting all 16 SAC-8050 failures + roll-swing yaw blowup."""
    specs = select_cases()
    out = []
    for s in specs:
        g = s["group"]
        sid = s["id"]
        if g in ("record", "slope", "motion"):
            out.append(s)
        elif g == "switch" and any(k in sid for k in ("-3-", "-4-", "-5-")) and sid.endswith("--1"):
            out.append(s)
        elif g == "roll" and "-15-0.38-" in sid and "alternate_step" in sid:
            out.append(s)
    return out


def gate_eval(w, gspecs, replay_map, workers=16):
    """Fast 1 ms arena swing gate (replay448 + pure roll swing) on the 68 high-signal cases."""
    from drive_suite import inputs as cmd_inputs

    def one(job):
        s, mode = job
        _, dur = cmd_inputs(s)
        n_steps = (dur + 19999) // 20000
        ext = replay_map[s["id"]] if mode == "replay448" else swing_waveform("roll", n_steps)
        end, d = run_trace(s, False, True, w, external=ext)
        return dict(
            id=s["id"],
            group=s["group"],
            mode=mode,
            live=int(end == "time"),
            end=end,
            raw_v=float(np.abs(d["v"] - d["raw_v"]).mean()),
            raw_w=float(np.abs(d["yaw"] - d["raw_w"]).mean()),
            w_sat_ms=float(np.maximum(d["sat_l"], d["sat_r"]).sum()),
        )

    jobs = [(s, m) for s in gspecs for m in ("replay448", "roll")]
    with ThreadPoolExecutor(workers) as pool:
        rows = list(pool.map(one, jobs))

    out = {}
    for mode in ("replay448", "roll"):
        sub = [r for r in rows if r["mode"] == mode]
        live_rows = [r for r in sub if r["live"]]
        out[f"{mode}_live"] = len(live_rows)
        out[f"{mode}_n"] = len(sub)
        out[f"{mode}_rec_live"] = sum(r["live"] for r in sub if r["group"] == "record")
        out[f"{mode}_slope_live"] = sum(r["live"] for r in sub if r["group"] == "slope")
        out[f"{mode}_raw_v"] = round(float(np.mean([r["raw_v"] for r in live_rows])), 4) if live_rows else 9.9
        out[f"{mode}_raw_w"] = round(float(np.mean([r["raw_w"] for r in live_rows])), 4) if live_rows else 9.9
        out[f"{mode}_wsat_med"] = round(float(np.median([r["w_sat_ms"] for r in live_rows])), 1) if live_rows else 9999.0
    return out, rows


def preheat_q(net, replay, steps, out):
    with torch.no_grad():
        rewards = replay.data[: replay.count, sac.R]
        end = replay.data[: replay.count, sac.R + 1]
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
        if i % 500 == 0 or i == steps - 1:
            if not torch.isfinite(v).all().item() or v[2].item() > 1000.0:
                raise FloatingPointError(f"Q diverged during preheat step {i}: {v.tolist()}")
            log.append(
                dict(
                    step=i + 1,
                    prior=float(prior),
                    **dict(zip(("loss", "grad", "qmax", "td", "gap"), v.tolist(), strict=True)),
                )
            )
    save(out / "preheat.tsv", log)
    print(f"Preheat done ({steps} steps): last={log[-1]}", flush=True)


def run(out: Path, total: int, warm_per_bank: int, preheat_steps: int, check_every: int, smoke: bool):
    out.mkdir(parents=True, exist_ok=True)
    init(1)
    rng = np.random.default_rng(SEED)
    base = parent(8050)
    net = ArenaTuneSAC(base)
    replay = v8r.Replay(capacity=CAPACITY)
    ema = base.copy()

    gspecs = gate_cases()
    print(f"RL-1 SAC 8050 fine-tune: total={total}, gate_cases={len(gspecs)}, smoke={smoke}", flush=True)
    with ThreadPoolExecutor(16) as pool:
        replay_map = dict(pool.map(lambda s: (s["id"], replay448_targets(s, False)), gspecs))

    # Baseline batch-0 check
    t0 = clock()
    g0, _ = gate_eval(ema, gspecs, replay_map)
    if not smoke:
        s0 = v8_check(out / "eval-0000", ema, 0, quick=False)
    else:
        s0 = v8_check(out / "eval-0000", ema, 0, quick=True)
    base_report = dict(batch=0, eval_s=round(clock() - t0, 1), **g0,
                       park_full=s0["park_full"], park_latch=s0["park_latch"],
                       park=s0.get("park", -1), park_completed=s0.get("park_completed", -1),
                       fast=s0.get("fast", -1), speed_3=round(float(s0.get("speed") or -1), 5),
                       restart=s0.get("restart", -1), rev_brake=s0.get("reverse_brake", -1),
                       road=s0.get("road", -1), complete=s0.get("complete", -1))
    print("BATCH 0 BASELINE:", json.dumps(base_report, default=lambda v: v.item() if hasattr(v, "item") else float(v)), flush=True)

    # Phase 1: Warmup across all 16 banks of the mixed course
    tw = clock()
    warm_batches = 0
    weights = net.actor.native()
    for b in range(16):
        specs = mixed_bank(b, fixed=True, level=1.0)
        pool = Sampler(specs)
        for k in range(warm_per_bank):
            warm_batches += 1
            normal = rng.standard_normal((LANES, HORIZON, 4), dtype="f")
            rows, extra = sac.sample(pool, weights, normal, BOUNDS, bank_end=(k == warm_per_bank - 1))
            if not np.isfinite(rows).all():
                raise FloatingPointError("nonfinite warmup rollout")
            replay.add(pack_rl1(rows, extra, warm_batches))
    torch.cuda.synchronize()
    print(f"Warmup collected {replay.count} steps ({warm_batches} batches) in {clock()-tw:.1f}s", flush=True)

    preheat_q(net, replay, preheat_steps, out)

    # Phase 2: Fine-tune up to `total` batches (16 banks * 50 batches/bank = 800 batches)
    reports = [base_report]
    logs = []
    best_key = None
    best_batch = 0
    pool = None

    for batch in range(1, total + 1):
        bank_idx = (batch - 1) // BANK
        if (batch - 1) % BANK == 0:
            # Start at bank 16 (fresh cycle disjoint from warmup banks 0..15)
            specs = mixed_bank(16 + bank_idx, fixed=True, level=1.0)
            pool = Sampler(specs)
        net.schedule(batch, total=total)
        t_s = clock()
        normal = rng.standard_normal((LANES, HORIZON, 4), dtype="f")
        rows, extra = sac.sample(pool, net.actor.native(), normal, BOUNDS, bank_end=(batch % BANK == 0))
        if not np.isfinite(rows).all():
            raise FloatingPointError(f"nonfinite rollout at batch {batch}")
        data = pack_rl1(rows, extra, batch)
        replay.add(data)
        t_c = clock()
        stats = net.update(replay, batch, UPDATES, SIZE)
        t_u = clock()
        raw = net.actor.export()
        if not np.isfinite(raw).all() or stats["q_abs_max"] > 1000.0:
            raise FloatingPointError(f"unsafe SAC update at batch {batch}: q_abs_max={stats['q_abs_max']}")
        ema += (raw - ema) * sac.EMA

        m = metrics(rows)
        logs.append(dict(
            batch=batch,
            bank=16 + bank_idx,
            ends=int((m["end"] > 1).sum()),
            sat=round(float(m["sat"].mean()), 4),
            reward=round(float(data[:, sac.R].mean()), 4),
            delta_norm=round(float(np.linalg.norm(ema - base)), 4),
            sample_s=round(t_c - t_s, 3),
            learn_s=round(t_u - t_c, 3),
            **{k: round(float(v), 5) for k, v in stats.items()},
        ))

        if batch % 50 == 0 or batch == total:
            save(out / "updates.tsv.gz", logs)
            print(f"batch {batch:4d}/{total}: ends={logs[-1]['ends']:2d} sat={logs[-1]['sat']:.3f} "
                  f"r={logs[-1]['reward']:.3f} q={logs[-1]['q']:.1f} qmax={logs[-1]['q_abs_max']:.1f} "
                  f"dnorm={logs[-1]['delta_norm']:.3f} t={logs[-1]['sample_s']+logs[-1]['learn_s']:.2f}s",
                  flush=True)

        if batch % check_every == 0 or batch == total:
            ckpt_dir = out / f"ckpt-{batch:04d}"
            ckpt_dir.mkdir(exist_ok=True)
            np.save(ckpt_dir / "ema.npy", ema)
            np.save(ckpt_dir / "raw.npy", raw)
            t_e = clock()
            gm, _ = gate_eval(ema, gspecs, replay_map)
            sc = v8_check(ckpt_dir / "screen", ema, batch, quick=smoke)
            rep = dict(
                batch=batch,
                eval_s=round(clock() - t_e, 1),
                **gm,
                park_full=sc["park_full"],
                park_latch=sc["park_latch"],
                park=sc.get("park", -1),
                park_completed=sc.get("park_completed", -1),
                fast=sc.get("fast", -1),
                speed_3=round(float(sc.get("speed") or -1), 5),
                restart=sc.get("restart", -1),
                rev_brake=sc.get("reverse_brake", -1),
                road=sc.get("road", -1),
                complete=sc.get("complete", -1),
            )
            reports.append(rep)
            save(out / "reports.tsv", reports)
            print(f"CHECK {batch:4d}:", json.dumps(rep, default=lambda v: v.item() if hasattr(v, "item") else float(v)), flush=True)

            # Track best stable candidate
            safe_ok = (
                rep["park_full"] == 10
                and rep["park_latch"] == 10
                and (
                    smoke
                    or (
                        rep["park"] >= 17
                        and rep["fast"] == 10
                        and 0 <= rep["speed_3"] <= 0.040
                        and rep["restart"] == 6
                    )
                )
            )
            if safe_ok:
                key = (rep["replay448_live"], rep["roll_live"], -rep["roll_raw_w"], -rep["replay448_wsat_med"])
                if best_key is None or key > best_key:
                    best_key = key
                    best_batch = batch
                    np.save(out / "best_ema.npy", ema)

            # Hard early-stop safety & progress gate
            if not smoke and batch >= 400:
                if rep["park_full"] < 10 or rep["park"] < 16 or rep["fast"] < 9 or rep["speed_3"] > 0.045 or rep["speed_3"] < 0:
                    print(f"EARLY STOP at batch {batch}: safety/regression violation", flush=True)
                    (out / "stop.json").write_text(json.dumps({"batch": batch, "reason": "regression", "best_batch": best_batch}))
                    return
                if batch == 400 and rep["replay448_live"] <= base_report["replay448_live"] and rep["roll_raw_w"] > base_report["roll_raw_w"] * 0.85:
                    print(f"EARLY STOP at batch {batch}: no arena/yaw improvement", flush=True)
                    (out / "stop.json").write_text(json.dumps({"batch": batch, "reason": "no_progress", "best_batch": best_batch}))
                    return

    (out / "stop.json").write_text(json.dumps({"batch": total, "reason": "budget", "best_batch": best_batch}))
    print(f"DONE: budget={total}, best_batch={best_batch}, best_key={best_key}", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--total", type=int, default=800)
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
