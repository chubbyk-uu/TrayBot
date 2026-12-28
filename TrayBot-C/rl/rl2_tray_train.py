"""RL-2 冻结 r4-200 底盘，从零训练双分支 SAC 自由球托盘（16 组混合课程 + 横滚/球速加强奖励）。"""

import argparse
import gzip
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
import v8_tray as tr
from drive_run import capture, cases
from drive_suite import WEIGHTS, inputs
from rl0_chassis import run_trace
from rl1_course import BANK, HORIZON, LANES, mixed_bank
from rl1_reward import score as rl2_score
from v7 import init
from v8_archive import save
from v8_stop import restore, snapshot
from v76pure_sample import Sampler, inputs as row_inputs, metrics
from v76tray_eval import cases as legacy_cases, evaluate as legacy_evaluate

clock = time.monotonic

SEED = 2_142_000_000
TOTAL = 3200
CHASSIS_PATH = Path("reference/rl1-chassis/ema.npy")


def rl2_bounds(batch, total=TOTAL):
    t = np.clip((batch - 800) / max(1, total - 1600), 0.0, 1.0)
    return np.r_[np.log(tr.QUIET), (1.0 - t) * np.log(tr.COLD) + t * np.log(tr.CRUISE)].astype("f")


def pack_rl2(rows, extra, batch):
    if extra.shape[-1] != 204:
        raise ValueError("missing pre-reset tray observation")
    x, m = row_inputs(rows), metrics(rows)
    s, nxt, raw = sac.transition(rows, extra, free=True)
    lp = sac.log_prob(*map(torch.from_numpy, (raw, x["mean"][..., 2:], np.log(extra[..., 2:4]))))
    data = np.empty((*raw.shape[:2], tr.Replay.width), "f")
    data[..., : tr.STATE], data[..., tr.STATE : tr.A] = s, nxt
    data[..., tr.A : tr.R] = np.tanh(0.5 * raw)
    data[..., tr.R], data[..., tr.R + 1] = rl2_score(rows, free=True), m["end"]
    data[..., tr.R + 2 : tr.TAG] = extra[..., :2]
    data[..., tr.TAG] = batch
    data[..., tr.TAG + 1] = np.arange(len(rows))[:, None]
    for j, key in enumerate(("episode", "age", "dt", "parked"), 2):
        data[..., tr.TAG + j] = m[key]
    data[..., tr.RAW : -1] = raw
    data[..., -1] = lp.numpy()
    return data.reshape(-1, tr.Replay.width)


class RL2TraySAC(tr.SAC):
    def schedule(self, batch):
        self.before.load_state_dict(self.actor.state_dict())
        self.weight.fill_(np.interp(batch, [1, 300, 1200], [0.50, 0.15, 0.04]))
        lr = sac.rates(batch, TOTAL)
        lr[0] *= np.interp(batch, [1, 300], [0.10, 0.40])
        self.lr.copy_(torch.from_numpy(lr))
        self.b.copy_(torch.from_numpy(rl2_bounds(batch, TOTAL)))


def monitor_arena_cases():
    """Drive-Plan Sec. 5 fast 114 cases + ALL remaining 68 switch cases = 182 cases.
    Excludes open-loop V2.1 recordings (record/*) from model selection & early-stop ranking."""
    plan = cases(WEIGHTS / "plan.jsonl.gz")
    switch = cases(WEIGHTS / "switch.jsonl.gz")
    selected = []
    seen = set()

    def add(s):
        if s["id"] not in seen:
            seen.add(s["id"])
            selected.append(s)

    for s in switch:
        add(s)
    for s in plan:
        g = s["group"]
        sid = s["id"]
        if g == "response":
            add(s)
        elif g in ("flat", "slope", "cross", "straight") and any(f"-{k}-" in sid for k in (1, 2)):
            add(s)
        elif g == "motion" and "/center/" in sid:
            add(s)
        elif g == "roll" and "-0.38-" in sid and (
            (("alternate_step" in sid or "alternate_pit" in sid) and "-10-" in sid)
            or ("bank_flip" in sid and "-5-" in sid)
        ):
            add(s)
    return selected


def eval_arena(drive, tray, specs, workers=16):
    def one(s):
        end, d = run_trace(s, False, False, drive, tray)
        c = capture(d, end, False, False)
        # 20 ms planar relative ball speed RMS
        dbx = np.diff(d["bx"][::20]) / 0.02
        dby = np.diff(d["by"][::20]) / 0.02
        bspd_rms = float(np.sqrt(np.mean(dbx * dbx + dby * dby))) if len(dbx) else 0.0
        return dict(id=s["id"], group=s["group"], sport=int(s["sport"]), bspd_rms=bspd_rms, **c)

    with ThreadPoolExecutor(workers) as pool:
        rows = list(pool.map(one, specs))

    live = [r for r in rows if r["end"] == "time"]
    line = [r for r in live if r["peak_mm"] <= 100.0]
    sw = [r for r in rows if r["group"] == "switch"]
    sw_live = [r for r in sw if r["end"] == "time"]
    sw_line = [r for r in sw_live if r["peak_mm"] <= 100.0]
    rl = [r for r in rows if r["group"] == "roll"]
    rl_live = [r for r in rl if r["end"] == "time"]
    rl_line = [r for r in rl_live if r["peak_mm"] <= 100.0]
    return dict(
        arena_n=len(rows),
        live=len(live),
        line=len(line),
        rim=sum(r["end"] == "rim" for r in rows),
        tilt=sum(r["end"] == "tilt" for r in rows),
        sw_live=len(sw_live),
        sw_line=len(sw_line),
        roll_live=len(rl_live),
        roll_line=len(rl_line),
        ball_rms=round(float(np.mean([r["rms_mm"] for r in live])), 2) if live else 999.0,
        bspd_rms=round(float(np.mean([r["bspd_rms"] for r in live])), 4) if live else 9.9,
        roll_sat_n=sum(r["roll_sat_ms"] > 0 for r in rows),
        roll_sat_max=round(float(max(r["roll_sat_ms"] for r in rows)), 1),
    ), rows


def eval_legacy(drive, tray, full=False, workers=16):
    all_c = list(legacy_cases())
    if not full:
        sub = [c for c in all_c if c[0].startswith(("park/", "restart/"))]
    else:
        sub = [
            c
            for c in all_c
            if c[0].startswith(("M3/", "slalom/", "brake/", "park/", "stand/", "restart/", "road/"))
            or (c[0].startswith("manual/") and not c[1]["sport"] and not c[1]["id"].startswith("pad"))
        ]
    with ThreadPoolExecutor(workers) as pool:
        rows = list(pool.map(legacy_evaluate, [(None, "ema", drive, tray, False, c) for c in sub]))
    park = [r for r in rows if r["group"] == "park"]
    out = dict(
        park=sum(r["passed"] for r in park),
        park_comp=sum(r["end"] == "time" for r in park),
        park_max_mm=round(float(max(r["net_mm"] for r in park)), 2) if park else 999.0,
        park_pitch=round(float(max((r["pitch"] or 99.0) for r in park)), 3) if park else 99.0,
        park_roll=round(float(max((r["roll"] or 99.0) for r in park)), 3) if park else 99.0,
        restart=sum(r["passed"] for r in rows if r["group"] == "restart"),
    )
    if full:
        flat = [r for r in rows if r["group"] in ("M3", "slalom", "brake")]
        road = [r for r in rows if r["group"] == "road"]
        stand = [r for r in rows if r["group"] == "stand"]
        std = [r for r in rows if r["group"] == "standard"]
        out.update(
            flat=sum(r["passed"] for r in flat),
            stand=sum(r["passed"] for r in stand),
            standard=sum(r["passed"] for r in std),
            road=sum(r["passed"] for r in road),
            road_comp=sum(r["end"] == "time" for r in road),
            road_rms=round(float(np.mean([r["rms"] for r in road if r["end"] == "time"])), 2),
        )
    return out


def record_jsonl(path, row):
    with path.open("a") as f:
        print(json.dumps(row, allow_nan=False, default=lambda v: v.item() if hasattr(v, "item") else float(v)), file=f)


def run(out: Path, total: int, check_every: int, smoke: bool, resume: bool):
    start = clock()
    seed = SEED + int(smoke) * 100_000
    init(seed)
    rng = np.random.default_rng(seed)
    drive = np.load(CHASSIS_PATH).astype(np.float32)
    drive_copy = drive.copy()
    net = RL2TraySAC()
    first, prior = 1, 0.0
    nxt = live = None
    reports = []
    best_key = None
    best_batch = 0
    stale = 0

    if resume:
        replay, ema, d = restore(out / "resume.pt", net, rng, tr.Replay)
        assert d["phase"] == "rl2_tray" and d["seed"] == seed and not smoke
        first, prior = d["batch"] + 1, d["elapsed"]
        reports = d.get("reports", [])
        best_key = tuple(d["best_key"]) if d.get("best_key") is not None else None
        best_batch = d.get("best_batch", 0)
        stale = d.get("stale", 0)
    else:
        out.mkdir(parents=True, exist_ok=True)
        replay = tr.Replay(tr.CAPACITY)
        ema = net.actor.native()[0].copy()
        np.save(out / "initial.npy", ema)
        record_jsonl(
            out / "config.json",
            {
                "seed": seed,
                "smoke": smoke,
                "chassis": str(CHASSIS_PATH),
                "total": 51 if smoke else total,
                "check_every": check_every,
                "device": torch.cuda.get_device_name(),
                "torch": str(torch.__version__),
                "capacity": tr.CAPACITY,
                "updates": tr.UPDATES,
                "size": tr.SIZE,
                "quiet": tr.QUIET,
                "cold": tr.COLD,
                "cruise": tr.CRUISE,
            },
        )

    arena_specs = monitor_arena_cases()
    print(f"RL-2 dual-branch SAC tray: chassis={CHASSIS_PATH}, total={51 if smoke else total}, monitor_arena={len(arena_specs)}, smoke={smoke}", flush=True)

    weights = net.actor.native()
    target_total = 51 if smoke else total
    pool = None

    for j in range(first, target_total + 1):
        if (j - 1) % BANK == 0:
            bank_idx = (j - 1) // BANK
            # Ramp difficulty 0.35 -> 1.0 across first 8 banks (400 batches), then full 1.0.
            level = 1.0 if smoke else min(1.0, 0.35 + 0.65 * (bank_idx / 8.0))
            specs = mixed_bank(bank_idx, fixed=False, level=level)
            record_jsonl(out / "course.jsonl", {"batch": j, "bank": bank_idx, "level": round(level, 4)})
            pool = Sampler(specs)

        noise = rng.standard_normal((LANES, HORIZON, 4), dtype="f")
        t_s = clock()
        rows, extra = sac.sample(
            pool, weights, noise, rl2_bounds(j, total), bank_end=(j % BANK == 0), frozen=drive
        )
        t_c = clock()
        if not np.isfinite(rows).all():
            raise FloatingPointError(f"nonfinite rollout at batch {j}")
        data = pack_rl2(rows, extra, j)
        x, m = row_inputs(rows), metrics(rows)
        # Hard check: frozen chassis has ZERO wheel exploration and never mutates.
        np.testing.assert_array_equal(x["action"][..., :2], x["mean"][..., :2])
        if smoke:
            np.testing.assert_array_equal(drive, drive_copy)
            valid = m["end"][:, :-1] == 0
            np.testing.assert_array_equal(extra[:, :-1, 4:][valid], x["tray"][:, 1:][valid])
            if (j - 1) % BANK != 0:
                np.testing.assert_array_equal(nxt[live], x["tray"][live, 0])
            nxt, live = extra[:, -1, 4:].copy(), m["end"][:, -1] == 0

        replay.add(data)
        log = net.update(replay, j, tr.UPDATES, tr.SIZE) if j > tr.WARM else {}
        t_u = clock()
        weights = net.actor.native()
        if not all(np.isfinite(a).all() for a in weights):
            raise FloatingPointError(f"nonfinite actor at batch {j}")
        if log and log.get("q_abs_max", 0.0) > 1500.0:
            raise FloatingPointError(f"Q diverged at batch {j}: {log['q_abs_max']}")
        ema += (weights[0] - ema) * sac.EMA

        row = dict(
            batch=j,
            sample_s=round(t_c - t_s, 3),
            learn_s=round(t_u - t_c, 3),
            elapsed=round(prior + t_u - start, 1),
            reward=round(float(data[:, tr.R].mean()), 4),
            fail=int((m["end"] > 1).sum()),
            latched=round(float(m["parked"].mean()), 4),
            ball_mm=round(float(1000 * m["ball_rms"].mean()), 2),
            by_out=round(float(m["by_outward"].mean()), 4),
            roll_sat=round(float(m["roll_sat"].mean()), 4),
            **{k: round(float(v), 5) for k, v in log.items()},
        )
        record_jsonl(out / "updates.jsonl", row)

        if j % BANK == 0 or j == target_total:
            np.save(out / f"ema-{j:04d}.npy", ema)
            print(
                f"batch {j:4d}/{target_total} ({row['elapsed']:6.1f}s): fail={row['fail']:2d} "
                f"r={row['reward']:.3f} ball={row['ball_mm']:5.1f}mm by_out={row['by_out']:.3f} "
                f"rsat={row['roll_sat']:.4f} q={row.get('q', 0):.1f}",
                flush=True,
            )

        if not smoke and (j % check_every == 0 or j == target_total):
            t_e = clock()
            full_leg = (j % (2 * check_every) == 0) or (j == target_total)
            ar, _ = eval_arena(drive, ema, arena_specs)
            lg = eval_legacy(drive, ema, full=full_leg)
            rep = dict(batch=j, elapsed=row["elapsed"], eval_s=round(clock() - t_e, 1), **ar, **lg)
            reports.append(rep)
            save(out / "reports.tsv", reports)
            print(f"CHECK {j:4d}:", json.dumps(rep, default=lambda v: v.item() if hasattr(v, "item") else float(v)), flush=True)

            # Model selection key (strictly excludes open-loop record/*)
            cur_key = (
                int(rep["park"] >= 17),
                rep["line"],
                rep["live"],
                rep["sw_line"],
                -rep["roll_sat_n"],
                -rep["ball_rms"],
            )
            if best_key is None or cur_key > best_key:
                best_key = cur_key
                best_batch = j
                stale = 0
                np.save(out / "best_ema.npy", ema)
            elif j >= 1200:
                stale += 1

            snapshot(
                out / "resume.pt",
                net,
                replay,
                ema,
                rng,
                "rl2_tray",
                j,
                seed=seed,
                elapsed=row["elapsed"],
                reports=reports,
                best_key=list(best_key) if best_key is not None else None,
                best_batch=best_batch,
                stale=stale,
            )
            if j >= 1600 and stale >= 3:
                print(f"EARLY STOP at batch {j}: 3 consecutive checks without improvement (best={best_batch})", flush=True)
                (out / "stop.json").write_text(json.dumps({"batch": j, "reason": "plateau", "best_batch": best_batch}))
                break
        elif j % BANK == 0:
            snapshot(
                out / "resume.pt",
                net,
                replay,
                ema,
                rng,
                "rl2_tray",
                j,
                seed=seed,
                elapsed=row["elapsed"],
                reports=reports,
                best_key=list(best_key) if best_key is not None else None,
                best_batch=best_batch,
                stale=stale,
            )

    np.save(out / "last.npy", ema)
    if not (out / "stop.json").exists():
        (out / "stop.json").write_text(json.dumps({"batch": j, "reason": "budget", "best_batch": best_batch}))
    print(f"RL-2 FINISHED: batch={j}, best_batch={best_batch}, best_key={best_key}", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--total", type=int, default=TOTAL)
    p.add_argument("--check-every", type=int, default=400)
    p.add_argument("--smoke", action="store_true")
    p.add_argument("--resume", action="store_true")
    a = p.parse_args()
    run(a.out, a.total, a.check_every, a.smoke, a.resume)
