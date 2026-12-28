"""RL-2R2 横滚稳球专项微调：冻结 r4-200 底盘与驻车分支，只微调行驶托盘分支。

针对 RL-2R 38/36 次碰框中 17 次集中在横坡换边（且 15/17 无横滚饱和、14/17 穿心过冲）：
1. 在 v76pure.cpp 新增横向 140 ms 前视球峰 by_pred_peak = max(|by + 0.14 * vy|)，
   只罚预测冲过 60 mm 线的过冲/外滚风险，保留大偏距可控快速回中；
2. 给 roll_sat 加上 30%（6 ms）短时救球宽容区，避免抑制横坡反打时的有效横滚力矩；
3. 保留 2M 大回放池 + 每 10 批换组防遗忘，将 16 组混合课程中 switch 占比从 6.25% 提至 25%
   （4 组 switch + 2 组 roll_plan + 2 组 edge_timing + 4 组常规驾驶场 + 4 组基础课）；
4. 彻底锁死 actor.park 梯度（requires_grad_(False)），并锚定未锁存静区防进不去驻车。
"""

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
from drive_cross import exercise as cross_exercise
from drive_motion import edge_timing, roll_plan, training_bank
from rl1_course import HORIZON, LANES
from rl1_reward import terms as rl1_terms
from rl1_tune import gauss_kl
from rl2_tray_train import (
    CHASSIS_PATH,
    eval_arena,
    eval_legacy,
    monitor_arena_cases,
    record_jsonl,
)
from rl2_tray_tune import BOUNDS, CAPACITY, SIZE, UPDATES, preheat_tray_q
from torch import nn
from v7 import init
from v8_archive import save
from v8_course import plan as foundation_plan
from v76pure_sample import TRAY, Sampler, inputs as row_inputs, metrics

clock = time.monotonic

SEED = 2_144_000_000
FOUNDATION_SEED = 2_145_000_000
BANK_SMALL = 10


def rl2r2_terms(m):
    parts = rl1_terms(m, free=True)
    # 1) Allow <=6 ms (30% duty) roll rescue torque spikes; only penalize sustained saturation.
    sustained_tray = np.maximum(m["tray_sat"] - 0.25, 0.0) / 0.75
    sustained_roll = np.maximum(m["roll_sat"] - 0.30, 0.0) / 0.70
    parts["gimbal_sat"] = -0.08 * (sustained_tray ** 2) - 0.04 * (sustained_roll ** 2)
    # 2) Lateral 140 ms lookahead overshoot: zero for safe recentering (|by + 0.14*vy| <= 60 mm),
    # strong gradient right at center-crossing when lateral velocity would overshoot opposite rim.
    pred_ex = np.maximum(m["by_pred_peak"] - 0.060, 0.0)
    parts["lat_pred"] = -0.10 * (1.0 - np.exp(-pred_ex / 0.065))
    return parts


def rl2r2_score(rows):
    m = metrics(rows)
    reward = sum(rl2r2_terms(m).values()) * (m["dt"] / 0.02) - 11.0 * (m["end"] > 1)
    return reward.astype(np.float32)


def pack_rl2r2(rows, extra, batch):
    if extra.shape[-1] != 204:
        raise ValueError("missing pre-reset tray observation")
    x, m = row_inputs(rows), metrics(rows)
    s, nxt, raw = sac.transition(rows, extra, free=True)
    lp = sac.log_prob(*map(torch.from_numpy, (raw, x["mean"][..., 2:], np.log(extra[..., 2:4]))))
    data = np.empty((*raw.shape[:2], tr.Replay.width), "f")
    data[..., : tr.STATE], data[..., tr.STATE : tr.A] = s, nxt
    data[..., tr.A : tr.R] = np.tanh(0.5 * raw)
    data[..., tr.R], data[..., tr.R + 1] = rl2r2_score(rows), m["end"]
    data[..., tr.R + 2 : tr.TAG] = extra[..., :2]
    data[..., tr.TAG] = batch
    data[..., tr.TAG + 1] = np.arange(len(rows))[:, None]
    for j, key in enumerate(("episode", "age", "dt", "parked"), 2):
        data[..., tr.TAG + j] = m[key]
    data[..., tr.RAW : -1] = raw
    data[..., -1] = lp.numpy()
    return data.reshape(-1, tr.Replay.width)


def rl2r2_bank(bank: int):
    """16-bank cycle:
    - 4 switch (25%, randomized cross-slope switching, offset +500 fresh seeds)
    - 2 roll_plan (12.5%, alternating single-wheel impacts)
    - 2 edge_timing (12.5%, narrow obstacle counter-steer)
    - 4 general arena training_bank (25%, motion/slope/cross/edge/stress/flat/park)
    - 4 foundation (25%, flat 3 m/s, 18-config park, stand, restart, legacy dev roads)
    """
    cycle, pos = divmod(bank, 16)
    if pos in (0, 4, 8, 12):
        k = cycle * 4 + pos // 4
        return cross_exercise(500 + k, fixed=False)
    if pos in (1, 9):
        k = cycle * 2 + (pos == 9)
        return roll_plan(500 + k, fixed=False)
    if pos in (5, 13):
        k = cycle * 2 + (pos == 13)
        return edge_timing(500 + k, fixed=False)
    if pos in (2, 6, 10, 14):
        k = cycle * 4 + (pos - 2) // 4
        return training_bank(200 + k, fixed=False, level=1.0)
    # Foundation slots: 3, 7, 11, 15
    f_idx = cycle * 4 + pos // 4
    f_bank = min(194, 30 + (f_idx % 165))
    specs = foundation_plan(f_bank, seed_base=FOUNDATION_SEED + (f_idx // 165) * 20_000)
    out = []
    for s in specs:
        s = dict(s, fixed=False, deck="learned")
        for k in ("wave", "follow", "swing", "friction"):
            s.pop(k, None)
        out.append(s)
    return out


class RL2R2DriveOnlySAC(tr.SAC):
    def __init__(self, init_tray_weights, device="cuda", graph=True):
        super().__init__(norm=True, device=device, graph=graph)
        d_vec = torch.from_numpy(init_tray_weights[:TRAY].astype(np.float32)).to(device)
        p_vec = torch.from_numpy(init_tray_weights[TRAY:].astype(np.float32)).to(device)
        nn.utils.vector_to_parameters(d_vec, self.actor.drive.net.parameters())
        nn.utils.vector_to_parameters(p_vec, self.actor.park.net.parameters())
        np.testing.assert_array_equal(self.actor.native()[0], init_tray_weights)
        # Hard-freeze parking branch: zero gradient, excluded from actor optimizer.
        self.actor.park.requires_grad_(False)
        self.params[0] = list(self.actor.drive.parameters())
        self.optim[0] = torch.optim.Adam(
            self.params[0],
            lr=self.lr[0],
            eps=1e-6,
            fused=device == "cuda",
            capturable=device == "cuda",
        )
        self.b.copy_(torch.from_numpy(BOUNDS).to(device))
        self.origin = deepcopy(self.actor).requires_grad_(False)
        self.before = deepcopy(self.actor).requires_grad_(False)
        self.step_kl = torch.tensor(0.12, device=device)
        self.quiet_kl = torch.tensor(0.25, device=device)

    def policy_loss(self, state, g, mu, ls, objective):
        x = state[:, : self.obs]
        # Drive branch only participates when unlatched (x[:, 199] <= 0.5).
        unlatched = (x[:, 199] <= 0.5).float()
        with torch.no_grad():
            old_mu, old_ls = self.before.parameters_at(x, g, self.b)
            orig_mu, orig_ls = self.origin.parameters_at(x, g, self.b)
        kl_step = unlatched * gauss_kl(mu, ls, old_mu, old_ls)
        # Anchor quiet pre-latch regime so drive branch stays calm during 0..0.18 s park entry.
        kl_quiet = unlatched * (1.0 - g) * gauss_kl(mu, ls, orig_mu, orig_ls)
        return (unlatched * objective + self.step_kl * kl_step + self.quiet_kl * kl_quiet).mean()

    def schedule(self, batch, total=600):
        self.before.load_state_dict(self.actor.state_dict())
        t = min(1.0, max(0.0, (batch - 1) / max(1, total - 1)))
        f = 0.5 * (1.0 + math.cos(math.pi * t))
        actor_lr = 0.8e-5 + 1.7e-5 * f
        critic_lr = 1.5e-4 + 1.0e-4 * f
        alpha_lr = 3.0e-5 + 3.0e-5 * f
        self.lr.copy_(torch.tensor([actor_lr, critic_lr, alpha_lr], device=self.lr.device))
        self.step_kl.fill_(0.06 + 0.08 * f)


def run(out: Path, init_tray_path: Path, total: int, warm_per_bank: int, preheat_steps: int,
        check_every: int, smoke: bool):
    start = clock()
    seed = SEED + int(smoke) * 100_000
    init(seed)
    rng = np.random.default_rng(seed)
    out.mkdir(parents=True, exist_ok=True)

    drive = np.load(CHASSIS_PATH).astype(np.float32)
    init_tray = np.load(init_tray_path).astype(np.float32)
    park_frozen = init_tray[TRAY:].copy()
    net = RL2R2DriveOnlySAC(init_tray)
    replay = tr.Replay(CAPACITY)
    ema = init_tray.copy()
    arena_specs = monitor_arena_cases()
    print(f"RL-2R2 roll-braking tune: chassis={CHASSIS_PATH}, init={init_tray_path}, total={total}, "
          f"cap={CAPACITY}, bank_batches={BANK_SMALL}, monitor={len(arena_specs)}, smoke={smoke}", flush=True)

    # Batch 0 baseline
    t0 = clock()
    ar0, _ = eval_arena(drive, ema, arena_specs)
    lg0 = eval_legacy(drive, ema, full=not smoke)
    rep0 = dict(batch=0, elapsed=0.0, eval_s=round(clock() - t0, 1), **ar0, **lg0)
    print("BATCH 0 BASELINE:", json.dumps(rep0, default=lambda v: v.item() if hasattr(v, "item") else float(v)), flush=True)
    reports = [rep0]
    save(out / "reports.tsv", reports)

    # Phase 1: Warmup across all 16 banks
    tw = clock()
    weights = net.actor.native()
    wb = 0
    for b in range(16):
        specs = rl2r2_bank(b)
        pool = Sampler(specs)
        for k in range(warm_per_bank):
            wb += 1
            noise = rng.standard_normal((LANES, HORIZON, 4), dtype="f")
            rows, extra = sac.sample(pool, weights, noise, BOUNDS, bank_end=(k == warm_per_bank - 1), frozen=drive)
            if not np.isfinite(rows).all():
                raise FloatingPointError("nonfinite warmup rollout")
            replay.add(pack_rl2r2(rows, extra, wb))
    torch.cuda.synchronize()
    print(f"Warmup collected {replay.count} steps ({wb} batches across 16 banks) in {clock()-tw:.1f}s", flush=True)

    preheat_tray_q(net, replay, preheat_steps, out)

    def rank_key(rep):
        return (
            int(rep["park"] == 18 and rep["restart"] == 6 and rep["tilt"] == 0),
            -rep["rim"],
            rep["sw_live"],
            rep["line"],
            rep["sw_line"],
            -rep["ball_rms"],
        )

    best_key = rank_key(rep0)
    best_batch = 0
    np.save(out / "best_ema.npy", ema)
    stale = 0
    pool = None

    for j in range(1, total + 1):
        if (j - 1) % BANK_SMALL == 0:
            bank_idx = 16 + (j - 1) // BANK_SMALL
            specs = rl2r2_bank(bank_idx)
            pool = Sampler(specs)
        net.schedule(j, total=total)
        t_s = clock()
        noise = rng.standard_normal((LANES, HORIZON, 4), dtype="f")
        rows, extra = sac.sample(pool, net.actor.native(), noise, BOUNDS, bank_end=(j % BANK_SMALL == 0), frozen=drive)
        t_c = clock()
        if not np.isfinite(rows).all():
            raise FloatingPointError(f"nonfinite rollout at batch {j}")
        m = metrics(rows)
        data = pack_rl2r2(rows, extra, j)
        replay.add(data)
        log = net.update(replay, j, UPDATES, SIZE)
        t_u = clock()
        weights = net.actor.native()
        if not all(np.isfinite(a).all() for a in weights) or log.get("q_abs_max", 0.0) > 1500.0:
            raise FloatingPointError(f"unsafe update at batch {j}: q_abs_max={log.get('q_abs_max')}")
        np.testing.assert_array_equal(weights[0][TRAY:], park_frozen)
        ema += (weights[0] - ema) * sac.EMA
        ema[TRAY:] = park_frozen

        row = dict(
            batch=j,
            elapsed=round(t_u - start, 1),
            sample_s=round(t_c - t_s, 3),
            learn_s=round(t_u - t_c, 3),
            reward=round(float(data[:, tr.R].mean()), 4),
            fail=int((m["end"] > 1).sum()),
            ball_mm=round(float(1000 * m["ball_rms"].mean()), 2),
            by_pred=round(float(1000 * m["by_pred_peak"].mean()), 2),
            roll_sat=round(float(m["roll_sat"].mean()), 4),
            dnorm=round(float(np.linalg.norm(ema[:TRAY] - init_tray[:TRAY])), 3),
            **{k: round(float(v), 5) for k, v in log.items()},
        )
        record_jsonl(out / "updates.jsonl", row)

        if j % 50 == 0 or j == total:
            np.save(out / f"ema-{j:04d}.npy", ema)

        if j % 25 == 0:
            print(
                f"b={j:4d}/{total} t={row['elapsed']:6.1f}s r={row['reward']:+.3f} fail={row['fail']:2d} "
                f"ball={row['ball_mm']:5.2f}mm pred={row['by_pred']:5.2f}mm rsat={row['roll_sat']:.3f} "
                f"dnorm={row['dnorm']:.2f} qmax={row['q_abs_max']:.1f}",
                flush=True,
            )

        if j % check_every == 0 or j == total:
            te = clock()
            ar, _ = eval_arena(drive, ema, arena_specs)
            lg = eval_legacy(drive, ema, full=(j % (check_every * 2) == 0 or j == total) and not smoke)
            rep = dict(batch=j, elapsed=round(clock() - start, 1), eval_s=round(clock() - te, 1), **ar, **lg)
            reports.append(rep)
            save(out / "reports.tsv", reports)
            print(
                f"GATE b={j:4d}: arena live={ar['live']}/{ar['arena_n']} line={ar['line']} "
                f"rim={ar['rim']} tilt={ar['tilt']} sw={ar['sw_live']}/{ar['sw_line']} "
                f"roll={ar['roll_live']}/{ar['roll_line']} rms={ar['ball_rms']} bspd={ar['bspd_rms']} "
                f"rsat={ar['roll_sat_n']}({ar['roll_sat_max']}ms) | "
                f"park={lg['park']}/18({lg['park_max_mm']}mm) rst={lg['restart']}/6 "
                f"road={lg.get('road', '-')}",
                flush=True,
            )
            key = rank_key(rep)
            if key > best_key:
                best_key = key
                best_batch = j
                np.save(out / "best_ema.npy", ema)
                stale = 0
                print(f"  -> NEW BEST at batch {j}: key={key}", flush=True)
            else:
                stale += 1
                if stale >= 4 and j >= 250:
                    print(f"EARLY STOP at batch {j} (best={best_batch}, stale={stale})", flush=True)
                    break

    print(f"DONE in {clock()-start:.1f}s. Best batch={best_batch}, best_key={best_key}", flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--init", type=Path, default=Path("reference/rl2-tray/ema-0200.npy"))
    p.add_argument("--total", type=int, default=600)
    p.add_argument("--warm-per-bank", type=int, default=4)
    p.add_argument("--preheat", type=int, default=8000)
    p.add_argument("--check-every", type=int, default=50)
    p.add_argument("--smoke", action="store_true")
    a = p.parse_args()
    run(a.out, a.init, a.total, a.warm_per_bank, a.preheat, a.check_every, a.smoke)


if __name__ == "__main__":
    main()
