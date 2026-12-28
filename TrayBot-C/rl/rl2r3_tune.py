"""RL-2R3 纯托盘去噪 SAC + 物理刹停包络 CBF + 分层危险态回放。

针对 RL-2R2 暴露的四项实测根因做系统性修正（纯 SAC、零手写补偿、沿用原生双分支结构）：
1. 剥离冻结底盘不可控噪声项（speed/yaw/path/wheel_smooth），只保留托盘可控的
   存活 + 多尺度球心 + 物理二次刹停包络 CBF（40 ms 延迟前视 + v|v|/(2*2.5 m/s^2)）
   + 100 mm 守线 + 车身倾倒安全护栏 + 平滑/持续饱和，配合 γ=0.975（0.80 s 视界），
   将 Critic Q 尺度由 ~360 压至 ~35、TD 误差压低一个量级；
2. 探索标准差由 0.25° 提升至 ~1.1° 并余弦退火至 ~0.4°，让策略在横坡穿心 200 ms 窗口内
   真正采出 +5°..+15° 提前刹球对照动作；
3. 在同一连续回放池上做 50% 均匀 + 50% 危险态（r_stop > 55 mm / ball_peak > 45 mm / 终止
   及其前 6 拍 120 ms 因果前导窗口）分层采样，保持 3 步 Retrace 完整连续链路；
4. 彻底锁死 actor.park 梯度，只微调行驶托盘分支，保护 18/18 驻车与 6/6 再起步。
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
import v8r
from drive_cross import exercise as cross_exercise
from drive_motion import edge_timing, roll_plan, training_bank
from rl1_course import HORIZON, LANES
from rl1_tune import gauss_kl
from rl2_tray_train import (
    CHASSIS_PATH,
    eval_arena,
    eval_legacy,
    monitor_arena_cases,
    record_jsonl,
)
from torch import nn
from torch.nn import functional as F
from v7 import init
from v8_archive import save
from v8_course import plan as foundation_plan
from v76pure_sample import TRAY, Sampler, inputs as row_inputs, metrics

clock = time.monotonic

SEED = 2_146_000_000
FOUNDATION_SEED = 2_147_000_000
CAPACITY = 2_000_000
BANK_SMALL = 10
SIZE = 1024
UPDATES = 48
GAMMA = 0.975
DELTA = 1.0
QUIET = (0.0020, 0.0020, 0.009, 0.009)
DRIVE_HI = (0.025, 0.025, 0.110, 0.110)
DRIVE_LO = (0.010, 0.010, 0.042, 0.042)


def bounds_at(t: float) -> np.ndarray:
    f = 0.5 * (1.0 + math.cos(math.pi * min(1.0, max(0.0, t))))
    drive = f * np.log(DRIVE_HI) + (1.0 - f) * np.log(DRIVE_LO)
    return np.r_[np.log(QUIET), drive].astype("f")


def rl2r3_terms(m):
    def exp(x, width):
        return np.exp(-np.abs(x) / width)

    def kernel(x, width):
        return 1.0 / (1.0 + (x / width) ** 2)

    r = m["ball_rms"]
    alive = np.full_like(r, 0.25)
    ball = 0.30 * kernel(r, 0.015) + 0.45 * kernel(r, 0.055)

    # Physics stopping-envelope CBF: 40 ms latency lead + quadratic v*|v|/(2*2.5 m/s^2).
    stop_ex = np.maximum(m["r_stop_peak"] - 0.045, 0.0)
    y_stop_ex = np.maximum(m["by_stop_peak"] - 0.045, 0.0)
    cbf = -0.75 * (1.0 - exp(stop_ex, 0.075)) - 0.55 * (1.0 - exp(y_stop_ex, 0.070))

    # 100 mm line guard
    line_ex = np.maximum(m["ball_peak"] - 0.080, 0.0)
    line_guard = -0.35 * (1.0 - exp(line_ex, 0.055))

    # Chassis lean safety guard (silent during normal driving; prevents tray-induced tips)
    lean_ex = np.maximum(m["lean"] - 0.36, 0.0)
    roll = m["roll"]
    future_r = roll + 0.10 * m["roll_rate"]
    growing_r = np.maximum(np.abs(future_r) - np.maximum(0.24, np.abs(roll)), 0.0)
    chassis_guard = -0.35 * (1.0 - kernel(lean_ex, 0.14)) - 0.15 * (1.0 - kernel(growing_r, 0.12))

    # Smoothness & sustained saturation (allow <=5–6 ms rescue torque spikes for free)
    sustained_tray = np.maximum(m["tray_sat"] - 0.25, 0.0) / 0.75
    sustained_roll = np.maximum(m["roll_sat"] - 0.30, 0.0) / 0.70
    tray_cost = (
        -0.04 * (m["tray_slew"] ** 2)
        - 0.08 * (sustained_tray ** 2)
        - 0.04 * (sustained_roll ** 2)
    )
    return dict(
        alive=alive,
        ball=ball,
        cbf=cbf,
        line_guard=line_guard,
        chassis_guard=chassis_guard,
        tray_cost=tray_cost,
    )


def rl2r3_score(rows):
    m = metrics(rows)
    reward = sum(rl2r3_terms(m).values()) * (m["dt"] / 0.02) - 20.0 * (m["end"] > 1)
    return reward.astype(np.float32)


def pack_rl2r3(rows, extra, batch):
    if extra.shape[-1] != 204:
        raise ValueError("missing pre-reset tray observation")
    x, m = row_inputs(rows), metrics(rows)
    s, nxt, raw = sac.transition(rows, extra, free=True)
    lp = sac.log_prob(*map(torch.from_numpy, (raw, x["mean"][..., 2:], np.log(extra[..., 2:4]))))
    data = np.empty((*raw.shape[:2], tr.Replay.width), "f")
    data[..., : tr.STATE], data[..., tr.STATE : tr.A] = s, nxt
    data[..., tr.A : tr.R] = np.tanh(0.5 * raw)
    data[..., tr.R], data[..., tr.R + 1] = rl2r3_score(rows), m["end"]
    data[..., tr.R + 2 : tr.TAG] = extra[..., :2]
    data[..., tr.TAG] = batch
    data[..., tr.TAG + 1] = np.arange(len(rows))[:, None]
    for j, key in enumerate(("episode", "age", "dt", "parked"), 2):
        data[..., tr.TAG + j] = m[key]
    data[..., tr.RAW : -1] = raw
    data[..., -1] = lp.numpy()

    # Mark danger states + 6-step (120 ms) causal pre-window within each continuous episode.
    danger = (m["r_stop_peak"] > 0.055) | (m["ball_peak"] > 0.045) | (m["end"] > 1)
    for _ in range(6):
        danger[:, :-1] |= danger[:, 1:] & (m["end"][:, :-1] == 0)
    return data.reshape(-1, tr.Replay.width), danger.reshape(-1)


class StratifiedReplay(tr.Replay):
    """Same contiguous ring buffer for exact 3-step Retrace, with 50% danger-state sampling."""

    def __init__(self, capacity, device="cuda"):
        super().__init__(capacity, device=device)
        self.danger = torch.zeros(capacity, dtype=torch.bool, device=device)
        self.danger_idx = torch.empty(0, dtype=torch.long, device=device)

    def add_marked(self, rows, danger_mask):
        n = len(rows)
        head = self.cursor
        super().add(rows)
        mask_t = torch.from_numpy(danger_mask).to(self.danger.device, non_blocking=True)
        first = min(n, len(self.data) - head)
        self.danger[head : head + first] = mask_t[:first]
        if first < n:
            self.danger[: n - first] = mask_t[first:]
        self.danger_idx = torch.nonzero(self.danger[: self.count], as_tuple=False).flatten()

    def draw(self, size):
        half = size // 2
        n_d = int(self.danger_idx.numel())
        if n_d < 64:
            return super().draw(size)
        u_idx = torch.randint(self.count, (size - half,), device=self.data.device)
        d_sel = torch.randint(n_d, (half,), device=self.data.device)
        d_idx = self.danger_idx.index_select(0, d_sel)
        return self.sequence(torch.cat((u_idx, d_idx)))


def rl2r3_bank(bank: int):
    """16-bank cycle (fresh seeds disjoint from dev/public/RL-2R/RL-2R2):
    4 switch (25%) + 2 roll_plan (12.5%) + 2 edge_timing (12.5%)
    + 4 general arena (25%) + 4 foundation (25%).
    """
    cycle, pos = divmod(bank, 16)
    if pos in (0, 4, 8, 12):
        k = cycle * 4 + pos // 4
        return cross_exercise(1000 + k, fixed=False)
    if pos in (1, 9):
        k = cycle * 2 + (pos == 9)
        return roll_plan(1000 + k, fixed=False)
    if pos in (5, 13):
        k = cycle * 2 + (pos == 13)
        return edge_timing(1000 + k, fixed=False)
    if pos in (2, 6, 10, 14):
        k = cycle * 4 + (pos - 2) // 4
        return training_bank(400 + k, fixed=False, level=1.0)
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


class RL2R3PureTraySAC(tr.SAC):
    def __init__(self, init_tray_weights, device="cuda", graph=True):
        super().__init__(norm=True, device=device, graph=graph)
        d_vec = torch.from_numpy(init_tray_weights[:TRAY].astype(np.float32)).to(device)
        p_vec = torch.from_numpy(init_tray_weights[TRAY:].astype(np.float32)).to(device)
        nn.utils.vector_to_parameters(d_vec, self.actor.drive.net.parameters())
        nn.utils.vector_to_parameters(p_vec, self.actor.park.net.parameters())
        np.testing.assert_array_equal(self.actor.native()[0], init_tray_weights)
        # Hard-freeze parking branch
        self.actor.park.requires_grad_(False)
        self.params[0] = list(self.actor.drive.parameters())
        self.optim[0] = torch.optim.Adam(
            self.params[0],
            lr=self.lr[0],
            eps=1e-6,
            fused=device == "cuda",
            capturable=device == "cuda",
        )
        self.b.copy_(torch.from_numpy(bounds_at(0.0)).to(device))
        self.origin = deepcopy(self.actor).requires_grad_(False)
        self.before = deepcopy(self.actor).requires_grad_(False)
        self.step_kl = torch.tensor(0.10, device=device)
        self.quiet_kl = torch.tensor(0.25, device=device)

    @torch.no_grad()
    def backup(self, rows, eps):
        action = 2 * self.state_size
        reward = action + 2
        nxt = rows[..., self.state_size : action]
        ng = rows[..., reward + 3]
        na, nlp, mu, ls = self.actor.draw(nxt[..., : self.obs], ng, self.b, eps[:-1])
        s = torch.cat((nxt, rows[1:, :, : self.state_size]))
        a = torch.cat((na, rows[1:, :, action : reward]))
        q = torch.minimum(*self.target(s, a)).reshape(s.shape[:2])
        q_next = q[: v8r.HORIZON] - self.entropy_cost(ng, nlp)
        one = rows[..., reward] + torch.where(rows[..., reward + 1] <= 1, GAMMA * q_next, 0.0)
        lp = sac.log_prob(rows[1:, :, self.raw_offset : self.raw_offset + 2], mu[:-1], ls[:-1])
        valid = v8r.links(rows, reward)
        c = torch.where(valid, v8r.LAMBDA * (lp - rows[1:, :, -1]).clamp_max(0).exp(), 0.0)
        c1, c2 = c.unbind()
        w = c1 * c2
        ret = one[0] + GAMMA * c1 * (one[1] - q[v8r.HORIZON]) + (GAMMA**2) * w * (one[2] - q[v8r.HORIZON + 1])
        return ret, c1.mean(), w.mean()

    def loss(self, q1, q2, y):
        return 0.5 * (F.huber_loss(q1, y, delta=DELTA) + F.huber_loss(q2, y, delta=DELTA))

    def policy_loss(self, state, g, mu, ls, objective):
        x = state[:, : self.obs]
        unlatched = (x[:, 199] <= 0.5).float()
        with torch.no_grad():
            old_mu, old_ls = self.before.parameters_at(x, g, self.b)
            orig_mu, orig_ls = self.origin.parameters_at(x, g, self.b)
        kl_step = unlatched * gauss_kl(mu, ls, old_mu, old_ls)
        kl_quiet = unlatched * (1.0 - g) * gauss_kl(mu, ls, orig_mu, orig_ls)
        return (unlatched * objective + self.step_kl * kl_step + self.quiet_kl * kl_quiet).mean()

    def schedule(self, batch, total=800):
        self.before.load_state_dict(self.actor.state_dict())
        t = min(1.0, max(0.0, (batch - 1) / max(1, total - 1)))
        f = 0.5 * (1.0 + math.cos(math.pi * t))
        actor_lr = 0.8e-5 + 2.7e-5 * f
        critic_lr = 1.0e-4 + 1.5e-4 * f
        alpha_lr = 3.0e-5 + 3.0e-5 * f
        self.lr.copy_(torch.tensor([actor_lr, critic_lr, alpha_lr], device=self.lr.device))
        self.step_kl.fill_(0.03 + 0.07 * f)
        self.b.copy_(torch.from_numpy(bounds_at(t)).to(self.b.device))


def preheat_q_gamma(net, replay, steps, out):
    with torch.no_grad():
        rewards = replay.data[: replay.count, tr.R]
        end = replay.data[: replay.count, tr.R + 1]
        prior = rewards.mean() / (1.0 - GAMMA * (end <= 1).float().mean())
        for q in (net.q, net.target):
            for head in (q.one, q.two):
                head[-1].bias.copy_(prior)
    net.lr[1] = 2.5e-4
    g = torch.cuda.CUDAGraph()

    def q_step(rows, eps):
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
            return torch.stack((loss, norm, q1.abs().max(), (q1 - y).abs().mean(), (q1 - q2).abs().mean()))

    log = []
    for i in range(steps):
        data = replay.draw(SIZE)
        noise = torch.randn(net.draws, SIZE, 2, device="cuda")
        if i < 3:
            v = q_step(data, noise)
        else:
            if i == 3:
                gx, ge = torch.empty_like(data), torch.empty_like(noise)
                with torch.cuda.graph(g):
                    gv = q_step(gx, ge)
            gx.copy_(data)
            ge.copy_(noise)
            g.replay()
            v = gv
        if i % 1000 == 0 or i == steps - 1:
            if not torch.isfinite(v).all().item() or v[2].item() > 500.0:
                raise FloatingPointError(f"Tray Q diverged at step {i}: {v.tolist()}")
            log.append(
                dict(
                    step=i + 1,
                    prior=float(prior),
                    **dict(zip(("loss", "grad", "qmax", "td", "gap"), v.tolist(), strict=True)),
                )
            )
    save(out / "preheat.tsv", log)
    print(f"Pure-Tray Q preheat done ({steps} steps): last={log[-1]}", flush=True)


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
    net = RL2R3PureTraySAC(init_tray)
    replay = StratifiedReplay(CAPACITY)
    ema = init_tray.copy()
    arena_specs = monitor_arena_cases()
    print(f"RL-2R3 pure-tray CBF+stratified SAC: init={init_tray_path}, total={total}, gamma={GAMMA}, "
          f"cap={CAPACITY}, bank_batches={BANK_SMALL}, monitor={len(arena_specs)}, smoke={smoke}", flush=True)

    # Batch 0 baseline
    t0 = clock()
    ar0, _ = eval_arena(drive, ema, arena_specs)
    lg0 = eval_legacy(drive, ema, full=not smoke)
    rep0 = dict(batch=0, elapsed=0.0, eval_s=round(clock() - t0, 1), **ar0, **lg0)
    print("BATCH 0 BASELINE:", json.dumps(rep0, default=lambda v: v.item() if hasattr(v, "item") else float(v)), flush=True)
    reports = [rep0]
    save(out / "reports.tsv", reports)

    # Phase 1: Warmup across all 16 banks with wide exploration
    tw = clock()
    weights = net.actor.native()
    b0 = bounds_at(0.0)
    wb = 0
    for b in range(16):
        specs = rl2r3_bank(b)
        pool = Sampler(specs)
        for k in range(warm_per_bank):
            wb += 1
            noise = rng.standard_normal((LANES, HORIZON, 4), dtype="f")
            rows, extra = sac.sample(pool, weights, noise, b0, bank_end=(k == warm_per_bank - 1), frozen=drive)
            if not np.isfinite(rows).all():
                raise FloatingPointError("nonfinite warmup rollout")
            data, dmask = pack_rl2r3(rows, extra, wb)
            replay.add_marked(data, dmask)
    torch.cuda.synchronize()
    print(f"Warmup collected {replay.count} steps ({wb} batches, danger={int(replay.danger_idx.numel())} "
          f"= {100*int(replay.danger_idx.numel())/max(1,replay.count):.1f}%) in {clock()-tw:.1f}s", flush=True)

    preheat_q_gamma(net, replay, preheat_steps, out)

    def rank_key(rep):
        return (
            int(rep["park"] == 18 and rep["restart"] == 6 and rep["tilt"] == 0),
            -rep["rim"],
            rep["line"],
            rep["sw_live"],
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
            specs = rl2r3_bank(bank_idx)
            pool = Sampler(specs)
        net.schedule(j, total=total)
        b_now = bounds_at((j - 1) / max(1, total - 1))
        t_s = clock()
        noise = rng.standard_normal((LANES, HORIZON, 4), dtype="f")
        rows, extra = sac.sample(pool, net.actor.native(), noise, b_now, bank_end=(j % BANK_SMALL == 0), frozen=drive)
        t_c = clock()
        if not np.isfinite(rows).all():
            raise FloatingPointError(f"nonfinite rollout at batch {j}")
        m = metrics(rows)
        data, dmask = pack_rl2r3(rows, extra, j)
        replay.add_marked(data, dmask)
        log = net.update(replay, j, UPDATES, SIZE)
        t_u = clock()
        weights = net.actor.native()
        if not all(np.isfinite(a).all() for a in weights) or log.get("q_abs_max", 0.0) > 500.0:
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
            rstop_mm=round(float(1000 * m["r_stop_peak"].mean()), 2),
            danger_pct=round(100.0 * int(replay.danger_idx.numel()) / max(1, replay.count), 1),
            dnorm=round(float(np.linalg.norm(ema[:TRAY] - init_tray[:TRAY])), 3),
            **{k: round(float(v), 5) for k, v in log.items()},
        )
        record_jsonl(out / "updates.jsonl", row)

        if j % 50 == 0 or j == total:
            np.save(out / f"ema-{j:04d}.npy", ema)

        if j % 25 == 0:
            print(
                f"b={j:4d}/{total} t={row['elapsed']:6.1f}s r={row['reward']:+.3f} fail={row['fail']:2d} "
                f"ball={row['ball_mm']:5.2f}mm rstop={row['rstop_mm']:5.2f}mm sig_d={row['sigma_d']:.4f} "
                f"td={row['td']:.3f} aclip={row['actor_clip']:.2f} dnorm={row['dnorm']:.2f} qmax={row['q_abs_max']:.1f}",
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
                if stale >= 6 and j >= 400:
                    print(f"EARLY STOP at batch {j} (best={best_batch}, stale={stale})", flush=True)
                    break

    print(f"DONE in {clock()-start:.1f}s. Best batch={best_batch}, best_key={best_key}", flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--init", type=Path, default=Path("reference/rl2-tray/ema-0150.npy"))
    p.add_argument("--total", type=int, default=800)
    p.add_argument("--warm-per-bank", type=int, default=6)
    p.add_argument("--preheat", type=int, default=12000)
    p.add_argument("--check-every", type=int, default=50)
    p.add_argument("--smoke", action="store_true")
    a = p.parse_args()
    run(a.out, a.init, a.total, a.warm_per_bank, a.preheat, a.check_every, a.smoke)


if __name__ == "__main__":
    main()
