"""V8-2R3 Step 1A & 1B: high-coverage slope-stop sampling and 5-way long-horizon Critic benchmark.

All Critic variants are trained on the exact same frozen Step 1A dataset collected by the
8050 Actor (zero-initialized 3-dim stop inputs -> bit-exact 8050 policy) and evaluated on a
strictly disjoint independent validation set over both 2.56 s (128 ticks) and 8.00 s (400 ticks).
"""

import argparse
import json
import math
import time
from copy import deepcopy
from pathlib import Path

import numpy as np
import torch
import v8_course as course
import v8_sac as sac
import v8_stop as stop_mod
import v8r
from torch.nn import functional as F
from v7 import init
from v8_archive import save
from v76pure_sample import Sampler, metrics

clock = time.monotonic

# Disjoint seed bases (no overlap with V8-2R, V8-2R2, dev/public/blind sets).
SEED_TRAIN = 2_014_930_000
SEED_VAL = 2_014_960_000
SEED_PAIR_TRAIN = 2_014_970_000

CHUNK = 256
BANKS = 12
BATCHES_PER_BANK = 8  # 8 * 256 = 2048 ticks = 40.96 s per lane (~1 full 40 s slope_stop episode)
LANES = 48

# Validation horizons (50 Hz decision ticks)
HORIZON_SHORT = 128  # 2.56 s
HORIZON_LONG = 400   # 8.00 s


def _make_slope_stop_spec(rng, base_seed, bank, slot):
    """Randomized slope_stop covering grade, height, mass mode, deck, speed, and optional push."""
    # 18 uphill + 6 downhill out of 24 slots per bank.
    uphill = slot < 18
    if uphill:
        # Concentrate 70% in 9.5..15.5 deg where 8050 shows creep/slip, keep 6.5..16.5 coverage.
        grade = rng.uniform(9.5, 15.5) if slot % 10 < 7 else rng.uniform(6.5, 16.5)
    else:
        grade = rng.uniform(6.0, 15.0)
    v = rng.uniform(0.75, 1.65)
    h = 630 + 100 * ((bank + slot) % 5)
    mode = ("fixed_mass", "linear_density")[(bank // 2 + slot) % 2]
    follow = (bank + slot // 2) % 2
    spec = {
        "group": "slope",
        "task": "slope_stop",
        "fixed": True,
        "seconds": 40,
        "seed": base_seed,
        "height": h,
        "mode": mode,
        "kind": "uphill" if uphill else "downhill",
        "grade": grade,
        "speed": v,
        "tilt": rng.uniform(-2.0, 2.0),
        "start": v * rng.uniform(5.7, 6.8),
        "length": v * rng.uniform(3.2, 4.2),
        "deck": "follow" if follow else "level",
        "follow": float(follow),
        "challenge": {},
    }
    # Add longitudinal stop-phase push to 4 of the 24 slope_stop lanes for push-recovery coverage.
    if slot in (3, 9, 15, 21):
        spec["onset_ms"] = int(rng.uniform(18_000, 28_000))
        spec["push"] = [float(rng.choice((-1.0, 1.0)) * rng.uniform(12.0, 24.0)), 0.0]
    return spec


def plan_r3(bank, seed_base=SEED_TRAIN):
    """48-lane bank: 24 diverse randomized slope_stop + 24 regular driving/parking lanes."""
    specs = course.plan(40 + bank, seed_base=seed_base)
    assert len(specs) == LANES
    # Replace existing slope_stop slots first, then evenly spaced other slots to reach exactly 24.
    existing = [i for i, s in enumerate(specs) if s["task"] == "slope_stop"]
    others = [i for i in range(0, LANES, 2) if i not in existing]
    if len(existing) + len(others) < 24:
        others += [i for i in range(1, LANES, 2) if i not in existing]
    replace_idx = (existing + others)[:24]
    assert len(replace_idx) == 24
    for slot, idx in enumerate(replace_idx):
        s_seed = seed_base + 500_000 + bank * 100 + slot
        rng = np.random.default_rng(s_seed)
        py_rng = _PyRng(rng)
        specs[idx] = _make_slope_stop_spec(py_rng, s_seed, bank, slot)
    assert len(specs) == LANES
    assert sum(s["task"] == "slope_stop" for s in specs) == 24
    return specs


class _PyRng:
    def __init__(self, np_rng):
        self._r = np_rng

    def uniform(self, lo, hi):
        return float(self._r.uniform(lo, hi))

    def choice(self, seq):
        return seq[int(self._r.integers(len(seq)))]


def zero_ref_mask(m):
    return (
        (m["raw_v"] == 0)
        & (m["raw_w"] == 0)
        & (m["mid_raw_v"] == 0)
        & (m["mid_raw_w"] == 0)
        & (m["ref_v"] == 0)
        & (m["ref_w"] == 0)
        & (m["mid_ref_v"] == 0)
        & (m["mid_ref_w"] == 0)
    )


def classify_buckets(specs, rows, extra):
    """Return integer bucket codes per transition (flattened L*T).

    0: driving (non-zero reference / motion)
    1: flat_park (flat parking / hold zero-ref)
    2: slope_unlatched_creep (uphill slope_stop, zero-ref, parked==0, v < -0.015 m/s)
    3: slope_latched_slip (uphill slope_stop, zero-ref, parked==1, |v|>0.005 or |travel|>0.03)
    4: slope_settled (slope_stop, zero-ref, settled/quiet)
    5: slope_push (slope_stop with push impulse active/post-push window)
    """
    m = metrics(rows)
    L, T = m["v"].shape
    zref = zero_ref_mask(m)
    is_slope_stop = np.array([s["task"] == "slope_stop" for s in specs], dtype=bool)[:, None]
    is_uphill = np.array([s.get("kind") == "uphill" for s in specs], dtype=bool)[:, None]
    has_push = np.array(["push" in s for s in specs], dtype=bool)[:, None]
    push_at = np.array([s.get("onset_ms", 1e12) * 1e-3 for s in specs], dtype=np.float32)[:, None]
    t_sec = m["age"] * 0.02

    parked = m["parked"] > 0.5
    v = m["v"]
    travel = extra[..., 4]

    bucket = np.zeros((L, T), dtype=np.uint8)
    bucket[zref & (~is_slope_stop)] = 1
    slope_z = zref & is_slope_stop
    bucket[slope_z] = 4
    push_win = slope_z & has_push & (t_sec >= push_at) & (t_sec <= push_at + 4.0)
    bucket[push_win] = 5
    latched_slip = slope_z & is_uphill & parked & ((np.abs(v) > 0.005) | (np.abs(travel) > 0.03))
    bucket[latched_slip] = 3
    unlatched_creep = slope_z & is_uphill & (~parked) & (v < -0.015)
    bucket[unlatched_creep] = 2
    return bucket.ravel()


BUCKET_NAMES = {
    0: "driving",
    1: "flat_park",
    2: "unlatched_creep",
    3: "latched_slip",
    4: "slope_settled",
    5: "slope_push",
}


def collect_step1a(out, start=8050, banks=BANKS, batches_per_bank=BATCHES_PER_BANK, chunk=CHUNK):
    """Collect high-coverage frozen-Actor dataset for Step 1A/1B."""
    out.mkdir(parents=True, exist_ok=True)
    net = stop_mod.FineTune(device="cpu")
    net.start(start)
    weights = net.actor.native()
    rng = np.random.default_rng(SEED_TRAIN + 1)

    total = banks * batches_per_bank * LANES * chunk
    data = np.empty((total, v8r.WIDTH), dtype=np.float32)
    buckets = np.empty(total, dtype=np.uint8)
    lane_seeds = np.empty(total, dtype=np.int64)

    cursor = 0
    batch_id = 0
    t0 = clock()
    creep_scenarios = set()
    creep_episodes = set()
    for bank in range(banks):
        specs = plan_r3(bank)
        pool = Sampler(specs)
        seeds_arr = np.repeat(np.array([s["seed"] for s in specs], dtype=np.int64), chunk)
        for b in range(batches_per_bank):
            batch_id += 1
            bank_end = b == batches_per_bank - 1
            normal = rng.standard_normal((LANES, chunk, 4), dtype="f")
            rows, extra = sac.sample(pool, weights, normal, stop_mod.B, bank_end=bank_end)
            if not np.isfinite(rows).all():
                raise FloatingPointError("nonfinite rollout in Step 1A")
            packed = stop_mod.pack(rows, extra, batch_id)
            bkt = classify_buckets(specs, rows, extra)
            n = len(packed)
            data[cursor : cursor + n] = packed
            buckets[cursor : cursor + n] = bkt
            lane_seeds[cursor : cursor + n] = seeds_arr
            # Track unique scenarios/episodes contributing unlatched_creep.
            m = metrics(rows)
            ep_flat = m["episode"].ravel()
            c_idx = np.flatnonzero(bkt == 2)
            for idx in c_idx:
                sc = int(seeds_arr[idx])
                creep_scenarios.add(sc)
                creep_episodes.add((sc, int(ep_flat[idx])))
            cursor += n

    elapsed = clock() - t0
    assert cursor == total
    counts = {name: int((buckets == code).sum()) for code, name in BUCKET_NAMES.items()}
    summary = {
        "start": start,
        "banks": banks,
        "batches_per_bank": batches_per_bank,
        "chunk": chunk,
        "total_transitions": total,
        "elapsed_s": elapsed,
        "buckets": counts,
        "unlatched_creep_scenarios": len(creep_scenarios),
        "unlatched_creep_episodes": len(creep_episodes),
    }
    np.save(out / "pool.npy", data)
    np.save(out / "buckets.npy", buckets)
    np.save(out / "lane_seeds.npy", lane_seeds)
    (out / "step1a_summary.json").write_text(json.dumps(summary, indent=2))
    return summary


def collect_pairs(out_path, seed_base, n_banks=8, start=8050, horizon_long=HORIZON_LONG):
    """Collect independent paired trajectories with both 2.56 s (128) and 8.00 s (400) returns.

    Two branches start from the exact same physics/estimator state, differ ONLY by ±1 sigma
    on common action at t=0, and share identical subsequent exploration noise.
    """
    net = stop_mod.FineTune(device="cpu")
    net.start(start)
    weights = net.actor.native()
    rng = np.random.default_rng(seed_base + 77)

    xs, ys, dr128s, dr400s, v128s, v400s = [], [], [], [], [], []
    meta_rows = []
    t0 = clock()
    for b in range(n_banks):
        # 24 slope_stop + 8 flat hold/park per bank = 32 lanes per bank.
        specs = plan_r3(b, seed_base=seed_base)
        selected = [s for s in specs if s["task"] == "slope_stop"]
        flat_holds = [s for s in specs if s["group"] == "park" and s["task"] == "hold"][:8]
        ss = selected + flat_holds
        for s in ss:
            if s["seconds"] < 40:
                s["seconds"] = 40
        L = len(ss)
        when = int(rng.integers(850, 1250))  # 17..25 s -> 400 ticks stays within 40 s (2000 ticks)
        before = rng.standard_normal((L, when, 4), dtype="f")
        future = rng.standard_normal((L, horizon_long, 4), dtype="f")
        sides = []
        v0_arr = None
        locked_arr = None
        travel_arr = None
        zref_arr = None
        for sign in (-1.0, 1.0):
            pool = Sampler(ss)
            for s0 in range(0, when, 512):
                sac.sample(pool, weights, before[:, s0 : s0 + 512], stop_mod.B)
            eps = future.copy()
            eps[:, 0, 0] = sign
            rows, extra = sac.sample(pool, weights, eps, stop_mod.B)
            z = stop_mod.pack(rows, extra, -1).reshape(L, horizon_long, -1)
            m = metrics(rows)
            if sign < 0:
                v0_arr = m["v"][:, 0].copy()
                locked_arr = (m["parked"][:, 0] > 0.5).astype(np.int32)
                travel_arr = extra[:, 0, 4].copy()
                zref_arr = zero_ref_mask(m)[:, 0].astype(np.int32)
            r128 = z[:, :HORIZON_SHORT, sac.R] @ (sac.GAMMA ** np.arange(HORIZON_SHORT))
            r400 = z[:, :, sac.R] @ (sac.GAMMA ** np.arange(horizon_long))
            val128 = (z[:, 0, sac.TAG + 2] == 0) & (z[:, :HORIZON_SHORT, sac.R + 1] == 0).all(1)
            val400 = (z[:, 0, sac.TAG + 2] == 0) & (z[:, :, sac.R + 1] == 0).all(1)
            sides.append((z[:, 0, : sac.R], r128, r400, val128, val400))
        a, c = sides
        np.testing.assert_array_equal(a[0][:, : sac.STATE], c[0][:, : sac.STATE])
        xs.append(a[0])
        ys.append(c[0])
        dr128s.append(c[1] - a[1])
        dr400s.append(c[2] - a[2])
        v128s.append(a[3] & c[3])
        v400s.append(a[4] & c[4])
        for i, s in enumerate(ss):
            kind = s.get("kind", "flat") if s["task"] == "slope_stop" else "flat"
            meta_rows.append(
                dict(
                    kind=kind,
                    task=s["task"],
                    seed=int(s["seed"]),
                    grade=float(s.get("grade", 0.0)),
                    height=int(s["height"]),
                    mode=s["mode"],
                    deck=s.get("deck", "level"),
                    when=when,
                    locked=int(locked_arr[i]),
                    v0=float(v0_arr[i]),
                    travel0=float(travel_arr[i]),
                    zero_ref=int(zref_arr[i]),
                    valid128=int(a[3][i] and c[3][i]),
                    valid400=int(a[4][i] and c[4][i]),
                    dr128=float(c[1][i] - a[1][i]),
                    dr400=float(c[2][i] - a[2][i]),
                )
            )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez(
        out_path,
        x=np.concatenate(xs),
        y=np.concatenate(ys),
        dr128=np.concatenate(dr128s),
        dr400=np.concatenate(dr400s),
        valid128=np.concatenate(v128s),
        valid400=np.concatenate(v400s),
        seeds=np.array([r["seed"] for r in meta_rows], dtype=np.int64),
        kind=np.array([r["kind"] for r in meta_rows]),
        locked=np.array([r["locked"] for r in meta_rows], dtype=np.int32),
        v0=np.array([r["v0"] for r in meta_rows], dtype=np.float32),
        travel0=np.array([r["travel0"] for r in meta_rows], dtype=np.float32),
        zero_ref=np.array([r["zero_ref"] for r in meta_rows], dtype=np.int32),
    )
    save(out_path.with_suffix(".tsv"), meta_rows)
    elapsed = clock() - t0
    n_creep = sum(
        r["kind"] == "uphill" and r["valid400"] and r["zero_ref"] and r["locked"] == 0 and r["v0"] < -0.015
        for r in meta_rows
    )
    n_up = sum(r["kind"] == "uphill" and r["valid400"] for r in meta_rows)
    return {"total": len(meta_rows), "uphill_valid400": n_up, "unlatched_creep_valid400": n_creep, "elapsed_s": elapsed}


# --- Step 1B: Generalized multi-step Retrace & near-policy n-step soft returns ---


class MultiStepReplay:
    """GPU replay buffer supporting arbitrary sequence length H."""

    def __init__(self, data_np, device="cuda"):
        self.data = torch.as_tensor(data_np, dtype=torch.float32, device=device)
        self.count = len(self.data)

    def sequence(self, idx, horizon):
        # Clamp start index so slots stay inside [0, count); broken boundaries are masked by links().
        slots = (idx[None, :] + torch.arange(horizon, device=idx.device)[:, None]) % self.count
        return self.data.index_select(0, slots.flatten()).view(horizon, -1, self.data.shape[-1])

    def draw(self, size, horizon):
        idx = torch.randint(self.count, (size,), device=self.data.device)
        return self.sequence(idx, horizon)


def links(rows):
    """Mask (H-1, B) where transition t connects continuously to t+1 within same episode & batch."""
    tag = rows[..., sac.TAG : sac.TAG + 4]
    same = (tag[:-1, :, :3] == tag[1:, :, :3]).all(-1)
    return same & (tag[1:, :, 3] == tag[:-1, :, 3] + 1) & (rows[:-1, :, sac.R + 1] == 0)


def retrace_n(one, actual, ratio_log, valid, lam):
    """Generalized H-step Retrace backup.

    one: (H, B) single-step soft targets r_t + I(end_t<=1)*gamma*(Q_tgt(s'_t, a'_t) - ent(g'_t, lp'_t))
    actual: (H-1, B) target Q(s_{t+1}, a_{t+1}) on actual behavior actions
    ratio_log: (H-1, B) log pi(a_{t+1}|s_{t+1}) - log mu(a_{t+1}|s_{t+1})
    valid: (H-1, B) boolean link mask
    Returns: (ret (B,), eff_len (B,) undiscounted 1 + sum prod c_k)
    """
    H = one.shape[0]
    if H == 1:
        return one[0], torch.ones_like(one[0])
    c = torch.where(valid, lam * ratio_log.clamp_max(0.0).exp(), torch.zeros_like(ratio_log))
    c_cum = torch.cumprod(c, dim=0)  # (H-1, B)
    gammas = (sac.GAMMA ** torch.arange(1, H, device=one.device, dtype=one.dtype)).unsqueeze(1)
    ret = one[0] + (gammas * c_cum * (one[1:] - actual)).sum(dim=0)
    eff_len = 1.0 + c_cum.sum(dim=0)
    return ret, eff_len


def nstep_soft_n(rewards, ends, ent_actual, boot_last, valid):
    """Near-policy unclipped H-step soft return (no importance-ratio truncation, no lambda decay).

    rewards: (H, B)
    ends: (H, B)
    ent_actual: (H-1, B) entropy_cost(g_{t+1}, lp_actual_{t+1}) for t=0..H-2
    boot_last: (H, B) discounted bootstrap term I(end_t<=1)*gamma*(Q_tgt(s'_t, a'_t) - ent(g'_t, lp'_t))
    valid: (H-1, B) continuous link mask
    Returns: (ret (B,), eff_len (B,) valid horizon length in [1, H])
    """
    H, B = rewards.shape
    device, dtype = rewards.device, rewards.dtype
    if H == 1:
        return rewards[0] + boot_last[0], torch.ones(B, device=device, dtype=dtype)
    prefix = torch.cumprod(valid.to(dtype), dim=0)  # (H-1, B), 1 while unbroken
    alive = torch.cat((torch.ones((1, B), device=device, dtype=dtype), prefix), dim=0)  # (H, B)
    gammas = (sac.GAMMA ** torch.arange(H, device=device, dtype=dtype)).unsqueeze(1)
    # Sum rewards along valid prefix; subtract soft entropy cost on intermediate steps t=1..L.
    ret = (gammas * alive * rewards).sum(dim=0)
    ret = ret - (gammas[1:] * prefix * ent_actual).sum(dim=0)
    # Bootstrap at the final valid step L (0-indexed in [0, H-1]).
    last_idx = prefix.sum(dim=0).long()  # (B,)
    col = torch.arange(B, device=device)
    boot_gamma = sac.GAMMA ** last_idx.to(dtype)
    ret = ret + boot_gamma * boot_last[last_idx, col]
    return ret, last_idx.to(dtype) + 1.0


@torch.no_grad()
def compute_backup(net, rows, eps, horizon, lam, mode="retrace"):
    """Compute Critic target y for rows (H, B, WIDTH) under 'retrace' or 'nstep'."""
    H, B = rows.shape[:2]
    nxt = rows[..., sac.STATE : sac.A]
    ng = rows[..., sac.R + 3]
    na, nlp, mu, ls = net.actor.draw(nxt[..., : net.obs], ng, net.b, eps)
    valid = links(rows)

    if mode == "retrace":
        s_cat = torch.cat((nxt, rows[1:, :, : sac.STATE]), dim=0)
        a_cat = torch.cat((na, rows[1:, :, sac.A : sac.R]), dim=0)
        q_all = torch.minimum(*net.target(s_cat.reshape(-1, sac.STATE), a_cat.reshape(-1, 2))).reshape(
            s_cat.shape[:2]
        )
        one = sac.bootstrap(
            rows[..., sac.R], rows[..., sac.R + 1], q_all[:H], net.entropy_cost(ng, nlp), 1.0
        )
        lp_pi = sac.log_prob(rows[1:, :, v8r.RAW : v8r.RAW + 2], mu[:-1], ls[:-1])
        ratio_log = lp_pi - rows[1:, :, -1]
        y, eff_len = retrace_n(one, q_all[H:], ratio_log, valid, lam)
        return y, eff_len
    if mode == "nstep":
        # Compute bootstrap only at the final valid step per sequence for speed + exactness!
        prefix = torch.cumprod(valid.to(torch.float32), dim=0)
        last_idx = prefix.sum(dim=0).long()
        col = torch.arange(B, device=rows.device)
        # Target Q only needed at last_idx -> huge speedup (1x instead of Hx target-Q forwards!)
        nxt_last = nxt[last_idx, col]
        na_last = na[last_idx, col]
        ng_last = ng[last_idx, col]
        nlp_last = nlp[last_idx, col]
        end_last = rows[last_idx, col, sac.R + 1]
        q_last = torch.minimum(*net.target(nxt_last, na_last))
        boot_term = torch.where(
            end_last <= 1.0, sac.GAMMA * (q_last - net.entropy_cost(ng_last, nlp_last)), 0.0
        )
        # Build boot_last matrix or directly sum:
        alive = torch.cat((torch.ones((1, B), device=rows.device), prefix), dim=0)
        gammas = (sac.GAMMA ** torch.arange(H, device=rows.device, dtype=torch.float32)).unsqueeze(1)
        # Use recorded behavior log-prob on intermediate steps (near-policy soft return).
        g_mid = rows[1:, :, sac.R + 2]
        lp_mid = rows[1:, :, -1]
        ent_mid = net.entropy_cost(g_mid, lp_mid)
        ret = (gammas * alive * rows[..., sac.R]).sum(dim=0) - (gammas[1:] * prefix * ent_mid).sum(dim=0)
        ret = ret + (sac.GAMMA ** last_idx.float()) * boot_term
        return ret, last_idx.float() + 1.0
    raise ValueError(f"unknown backup mode: {mode}")


@torch.no_grad()
def measure_effective_lengths(replay, buckets_np, net, horizon, lam, sample_per_bucket=4096, seed=42):
    """Measure undiscounted Retrace effective length (1 + sum prod c_k) per bucket under current net.actor."""
    rng = np.random.default_rng(seed)
    device = replay.data.device
    results = {}
    subsets = {"all": np.arange(replay.count)}
    for code, name in BUCKET_NAMES.items():
        idx = np.flatnonzero(buckets_np == code)
        if len(idx) > 0:
            subsets[name] = idx
    slope_idx = np.flatnonzero((buckets_np >= 2) & (buckets_np <= 5))
    if len(slope_idx) > 0:
        subsets["slope_stop_zero"] = slope_idx

    for name, pool_idx in subsets.items():
        n = min(sample_per_bucket, len(pool_idx))
        chosen = rng.choice(pool_idx, size=n, replace=False)
        eff_all = []
        valid_frac = []
        for s in range(0, n, 512):
            idx_t = torch.as_tensor(chosen[s : s + 512], device=device, dtype=torch.long)
            rows = replay.sequence(idx_t, horizon)
            valid = links(rows)
            # Policy log-prob on recorded actions (t=1..H-1):
            s_mid = rows[1:, :, : net.obs]
            g_mid = rows[1:, :, sac.R + 2]
            mu, ls = net.actor.parameters_at(s_mid, g_mid, net.b)
            lp_pi = sac.log_prob(rows[1:, :, v8r.RAW : v8r.RAW + 2], mu, ls)
            ratio_log = lp_pi - rows[1:, :, -1]
            c = torch.where(valid, lam * ratio_log.clamp_max(0.0).exp(), torch.zeros_like(ratio_log))
            c_cum = torch.cumprod(c, dim=0)
            eff = 1.0 + c_cum.sum(dim=0)
            eff_all.append(eff.cpu().numpy())
            valid_frac.append(valid.all(dim=0).float().cpu().numpy())
        eff_cat = np.concatenate(eff_all)
        vf_cat = np.concatenate(valid_frac)
        results[name] = {
            "n": int(len(pool_idx)),
            "eff_mean": float(eff_cat.mean()),
            "eff_median": float(np.median(eff_cat)),
            "eff_p10": float(np.percentile(eff_cat, 10)),
            "full_seq_frac": float(vf_cat.mean()),
        }
    return results


def load_actor_ema(net, ema_path):
    """Load an archived 137-dim stop-layer EMA (e.g., 8050+50) into net.actor while keeping spread head."""
    w = np.load(ema_path)
    assert w.dtype == np.float32
    assert abs(float(w[-1]) - stop_mod.TAG) < 1e-3, f"unexpected tag {w[-1]}"
    vec = w[:-1]
    layers = (net.actor.net[0].base, net.actor.net[2], net.actor.net[4])
    params = [p for layer in layers for p in layer.parameters()] + [net.actor.net[0].extra.weight]
    with torch.no_grad():
        i = 0
        for p in params:
            p.copy_(torch.from_numpy(vec[i : i + p.numel()]).view_as(p).to(p.device))
            i += p.numel()
        assert i == len(vec)


def init_critic_prior(net, replay):
    with torch.no_grad():
        rewards = replay.data[: replay.count, sac.R]
        end = replay.data[: replay.count, sac.R + 1]
        prior = rewards.mean() / (1.0 - sac.GAMMA * (end <= 1.0).float().mean())
        for q in (net.q, net.target):
            for head in (q.one, q.two):
                head[-1].bias.copy_(prior)
    return float(prior.item())


def train_critic_variant(
    name,
    replay,
    horizon,
    lam,
    mode,
    steps=10_000,
    batch_size=512,
    start=8050,
    seed=2014930,
    paired_train=None,
    paired_steps=1500,
):
    """Train a fresh twin-Q Critic on frozen Step 1A replay buffer."""
    torch.manual_seed(seed)
    np.random.seed(seed)
    net = stop_mod.FineTune(device="cuda", graph=False)
    net.start(start)
    prior = init_critic_prior(net, replay)
    net.optim[1].param_groups[0]["lr"] = 3e-4

    t0 = clock()
    logs = []
    for step in range(1, steps + 1):
        rows = replay.draw(batch_size, horizon)
        eps = torch.randn((horizon, batch_size, 2), device="cuda")
        y, eff = compute_backup(net, rows, eps, horizon, lam, mode=mode)
        x0 = rows[0]
        opt = net.optim[1]
        opt.zero_grad(set_to_none=True)
        q1, q2 = net.q(x0[:, : sac.STATE], x0[:, sac.A : sac.R])
        loss = net.loss(q1, q2, y)
        loss.backward()
        gnorm = torch.nn.utils.clip_grad_norm_(net.params[1], 10.0)
        opt.step()
        with torch.no_grad():
            torch._foreach_lerp_(list(net.target.parameters()), net.params[1], sac.TAU)
        if step % 1000 == 0 or step == 1:
            with torch.no_grad():
                td = (q1 - y).abs().mean().item()
                gap = (q1 - q2).abs().mean().item()
                qmax = q1.abs().max().item()
            if not math.isfinite(loss.item()) or qmax > 1000:
                raise FloatingPointError(f"Q diverged in {name} at step {step}")
            logs.append(
                dict(
                    variant=name,
                    step=step,
                    loss=float(loss.item()),
                    grad=float(gnorm.item()),
                    td=float(td),
                    gap=float(gap),
                    qmax=float(qmax),
                    eff_len=float(eff.mean().item()),
                )
            )

    if paired_train is not None and paired_steps > 0:
        px = torch.as_tensor(paired_train["x"], device="cuda", dtype=torch.float32)
        py = torch.as_tensor(paired_train["y"], device="cuda", dtype=torch.float32)
        pdr = torch.as_tensor(paired_train["dr400"], device="cuda", dtype=torch.float32)
        pidx = torch.as_tensor(np.flatnonzero(paired_train["valid400"]), device="cuda", dtype=torch.long)
        net.optim[1].param_groups[0]["lr"] = 6e-5
        for step in range(1, paired_steps + 1):
            rows = replay.draw(batch_size, horizon)
            eps = torch.randn((horizon, batch_size, 2), device="cuda")
            y, eff = compute_backup(net, rows, eps, horizon, lam, mode=mode)
            x0 = rows[0]
            opt = net.optim[1]
            opt.zero_grad(set_to_none=True)
            q1, q2 = net.q(x0[:, : sac.STATE], x0[:, sac.A : sac.R])
            sub = pidx[torch.randint(len(pidx), (128,), device="cuda")]
            qa1, qa2 = net.q(px[sub, : sac.STATE], px[sub, sac.A : sac.R])
            qb1, qb2 = net.q(py[sub, : sac.STATE], py[sub, sac.A : sac.R])
            dloss = F.smooth_l1_loss(qb1 - qa1, pdr[sub], beta=0.1) + F.smooth_l1_loss(
                qb2 - qa2, pdr[sub], beta=0.1
            )
            loss = net.loss(q1, q2, y) + dloss
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.params[1], 10.0)
            opt.step()
            with torch.no_grad():
                torch._foreach_lerp_(list(net.target.parameters()), net.params[1], sac.TAU)

    elapsed = clock() - t0
    return net, logs, {"variant": name, "prior": prior, "steps": steps, "paired_steps": paired_steps if paired_train is not None else 0, "elapsed_s": elapsed}


def _stat_block(dr, dq):
    n = len(dr)
    if n == 0:
        return dict(n=0, agree=0, agree_pct=0.0, mean_dr=0.0, mean_dq=0.0, t_dr=0.0, t_dq=0.0, sign_ok=False, corr=0.0, mae=0.0)
    agree = int(np.sum(dr * dq > 0))
    mdr, mdq = float(dr.mean()), float(dq.mean())
    sdr = float(dr.std(ddof=1)) if n > 1 else 0.0
    sdq = float(dq.std(ddof=1)) if n > 1 else 0.0
    tdr = mdr / (sdr / math.sqrt(n)) if sdr > 1e-12 else 0.0
    tdq = mdq / (sdq / math.sqrt(n)) if sdq > 1e-12 else 0.0
    corr = float(np.corrcoef(dr, dq)[0, 1]) if n > 2 and sdr > 1e-12 and sdq > 1e-12 else 0.0
    mae = float(np.abs(dq - dr).mean())
    # Statistically distinguishable from zero: |t_dq| >= 1.96 and same sign as mdr.
    sign_ok = bool((mdr * mdq > 0) and (abs(tdq) >= 1.96))
    return dict(
        n=n,
        agree=agree,
        agree_pct=100.0 * agree / n,
        mean_dr=mdr,
        mean_dq=mdq,
        t_dr=tdr,
        t_dq=tdq,
        sign_ok=sign_ok,
        corr=corr,
        mae=mae,
    )


@torch.no_grad()
def eval_critic_on_pairs(net, val_npz, variant_name):
    """Evaluate twin-Q action-difference accuracy across 2.56 s and 8.00 s and all subsets."""
    x = torch.as_tensor(val_npz["x"], device="cuda", dtype=torch.float32)
    y = torch.as_tensor(val_npz["y"], device="cuda", dtype=torch.float32)
    qa1, qa2 = net.q(x[:, : sac.STATE], x[:, sac.A : sac.R])
    qb1, qb2 = net.q(y[:, : sac.STATE], y[:, sac.A : sac.R])
    dq_min = (torch.minimum(qb1, qb2) - torch.minimum(qa1, qa2)).cpu().numpy()
    dq_mean = (0.5 * (qb1 + qb2) - 0.5 * (qa1 + qa2)).cpu().numpy()

    kind = val_npz["kind"]
    locked = val_npz["locked"]
    v0 = val_npz["v0"]
    zref = val_npz["zero_ref"]

    rows = []
    for h_label, dr_key, val_key, strong_thr in (
        ("2.56s", "dr128", "valid128", 0.10),
        ("8.00s", "dr400", "valid400", 0.20),
    ):
        dr = val_npz[dr_key]
        valid = val_npz[val_key].astype(bool)
        up = valid & (kind == "uphill")
        creep = up & (zref == 1) & (locked == 0) & (v0 < -0.015)
        latched_up = up & (zref == 1) & (locked == 1)
        down = valid & (kind == "downhill")
        flat = valid & (kind == "flat")

        masks = {
            "uphill_all": up,
            "uphill_strong": up & (np.abs(dr) > strong_thr),
            "unlatched_creep_all": creep,
            "unlatched_creep_strong": creep & (np.abs(dr) > strong_thr),
            "latched_uphill_all": latched_up,
            "latched_uphill_strong": latched_up & (np.abs(dr) > strong_thr),
            "downhill_all": down,
            "flat_all": flat,
        }
        for sub_name, mask in masks.items():
            st_min = _stat_block(dr[mask], dq_min[mask])
            st_mean = _stat_block(dr[mask], dq_mean[mask])
            rows.append(
                dict(
                    variant=variant_name,
                    horizon=h_label,
                    subset=sub_name,
                    **st_min,
                    meanq_agree_pct=st_mean["agree_pct"],
                    meanq_dq=st_mean["mean_dq"],
                    meanq_tdq=st_mean["t_dq"],
                )
            )
    return rows


def run_step1(out_dir, banks=BANKS, batches_per_bank=BATCHES_PER_BANK, steps=10_000, batch_size=512):
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    init(4)

    if (out / "step1a/step1a_summary.json").exists() and (out / "step1a/pool.npy").exists():
        print("=== Step 1A: Reusing existing dataset ===", flush=True)
        s1a = json.loads((out / "step1a/step1a_summary.json").read_text())
    else:
        print("=== Step 1A: Collecting high-coverage slope-stop dataset ===", flush=True)
        s1a = collect_step1a(out / "step1a", banks=banks, batches_per_bank=batches_per_bank)
    print(json.dumps(s1a, indent=2), flush=True)

    print("=== Step 1A: Collecting independent validation pairs (2.56 s & 8.00 s) ===", flush=True)
    val_info = collect_pairs(out / "val_pairs.npz", SEED_VAL, n_banks=10)
    print("val_pairs:", json.dumps(val_info), flush=True)

    print("=== Step 1A: Collecting disjoint paired-training reference set ===", flush=True)
    pt_info = collect_pairs(out / "train_pairs.npz", SEED_PAIR_TRAIN, n_banks=12)
    print("train_pairs:", json.dumps(pt_info), flush=True)

    # Assert strict seed disjointness across train pool, val pairs, and pair-train set.
    train_seeds = set(np.load(out / "step1a/lane_seeds.npy").tolist())
    val_npz = np.load(out / "val_pairs.npz")
    pt_npz = np.load(out / "train_pairs.npz")
    val_seeds = set(val_npz["seeds"].tolist())
    pt_seeds = set(pt_npz["seeds"].tolist())
    assert not (train_seeds & val_seeds), "train/val seed overlap!"
    assert not (train_seeds & pt_seeds), "train/pair-train seed overlap!"
    assert not (val_seeds & pt_seeds), "val/pair-train seed overlap!"

    # Load replay onto GPU once for all Step 1B tests.
    replay = MultiStepReplay(np.load(out / "step1a/pool.npy"), device="cuda")
    buckets = np.load(out / "step1a/buckets.npy")

    print("=== Step 1B: Effective Retrace length check (on-policy vs 8050+50 shifted EMA) ===", flush=True)
    eff_report = {}
    net_on = stop_mod.FineTune(device="cuda", graph=False)
    net_on.start(8050)
    net_shift = stop_mod.FineTune(device="cuda", graph=False)
    net_shift.start(8050)
    ema50 = Path("reference/rl-v82r2/primary/00050/ema.npy")
    if ema50.exists():
        load_actor_ema(net_shift, ema50)

    for tag, H, lam in (("H3_l090", 3, 0.90), ("H16_l097", 16, 0.97), ("H32_l099", 32, 0.99)):
        eff_report[f"onpolicy_{tag}"] = measure_effective_lengths(replay, buckets, net_on, H, lam)
        if ema50.exists():
            eff_report[f"shift8050p50_{tag}"] = measure_effective_lengths(replay, buckets, net_shift, H, lam)
            # Also check with wider quiet sigma floor (diagnostic only: common quiet [0.020, 0.045]).
            net_wide = deepcopy(net_shift)
            b_wide = stop_mod.B.copy()
            b_wide[0] = math.log(0.020)
            b_wide[2] = math.log(0.045)
            with torch.no_grad():
                net_wide.b.copy_(torch.from_numpy(b_wide).to(net_wide.b.device))
            eff_report[f"shift8050p50_wideQ_{tag}"] = measure_effective_lengths(replay, buckets, net_wide, H, lam)
    (out / "effective_lengths.json").write_text(json.dumps(eff_report, indent=2))
    for k in ("onpolicy_H32_l099", "shift8050p50_H32_l099", "shift8050p50_wideQ_H32_l099"):
        if k in eff_report:
            uc = eff_report[k].get("unlatched_creep", {})
            al = eff_report[k].get("all", {})
            print(f"  {k}: all={al.get('eff_mean',0):.2f}, unlatched_creep={uc.get('eff_mean',0):.2f} (n={uc.get('n',0)})", flush=True)

    print("=== Step 1B: Training 5 Critic variants on identical frozen dataset ===", flush=True)
    variants = [
        ("retrace_3", 3, 0.90, "retrace", None, 0),
        ("retrace_16", 16, 0.97, "retrace", None, 0),
        ("retrace_32", 32, 0.99, "retrace", None, 0),
        ("nstep_32", 32, 1.00, "nstep", None, 0),
        ("paired_diag", 32, 0.99, "retrace", pt_npz, 1500),
    ]
    all_eval = []
    all_logs = []
    timings = []
    for name, H, lam, mode, p_npz, p_steps in variants:
        print(f"--- Training {name} (H={H}, lam={lam}, mode={mode}) ---", flush=True)
        net_v, logs_v, t_info = train_critic_variant(
            name, replay, H, lam, mode, steps=steps, batch_size=batch_size, paired_train=p_npz, paired_steps=p_steps
        )
        timings.append(t_info)
        all_logs.extend(logs_v)
        eval_rows = eval_critic_on_pairs(net_v, val_npz, name)
        all_eval.extend(eval_rows)
        # Save critic checkpoint in case Step 2 is triggered.
        torch.save(net_v.checkpoint(), out / f"critic_{name}.pt")
        for r in eval_rows:
            if r["subset"] in ("uphill_strong", "unlatched_creep_all", "unlatched_creep_strong"):
                print(
                    f"  [{r['horizon']}] {r['subset']:23s} n={r['n']:3d} agree={r['agree_pct']:5.1f}% "
                    f"dr={r['mean_dr']:+.4f} dq={r['mean_dq']:+.4f} (t={r['t_dq']:+.2f}) corr={r['corr']:+.3f}",
                    flush=True,
                )

    save(out / "critic_eval.tsv", all_eval)
    save(out / "critic_logs.tsv", all_logs)
    (out / "timings.json").write_text(json.dumps(timings, indent=2))
    print("=== Step 1A/1B COMPLETE ===", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--banks", type=int, default=BANKS)
    p.add_argument("--batches-per-bank", type=int, default=BATCHES_PER_BANK)
    p.add_argument("--steps", type=int, default=10_000)
    p.add_argument("--batch-size", type=int, default=512)
    a = p.parse_args()
    run_step1(a.out, banks=a.banks, batches_per_bank=a.batches_per_bank, steps=a.steps, batch_size=a.batch_size)
