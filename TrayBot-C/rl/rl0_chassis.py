"""RL-0 底盘同扰动摆盘对照：固定球保留可动托盘与反作用，对比 PPO Joint 与 SAC 8050。"""

import argparse
import gzip
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from drive_coverage import policies
from drive_run import capture, cases
from drive_suite import WEIGHTS, inputs
from v8_archive import save, seal
from v76pure_sample import EMPTY, native

# World-frame tray swing modes (rad, Hz). Calibrated through v7::Servo (wn=32, zeta=0.9)
# to produce realistic 3–4 N·m peak gimbal reactions without permanently pinning at 4 N·m.
SWING_MODES = ("level", "roll", "pitch", "inphase", "antiphase", "indep", "replay448")


def swing_waveform(mode, n_steps, amp_p=0.22, amp_r=0.22, freq_p=2.8, freq_r=3.2):
    """50 Hz world-frame [pitch, roll] targets (rad), ramped in over 0.4 s."""
    t = np.arange(n_steps, dtype=np.float64) * 0.02
    ramp = np.clip(t / 0.4, 0.0, 1.0)
    out = np.zeros((n_steps, 2), dtype=np.float64)
    if mode == "level":
        return out
    if mode == "roll":
        out[:, 1] = ramp * amp_r * np.sin(2.0 * np.pi * freq_r * t)
    elif mode == "pitch":
        out[:, 0] = ramp * amp_p * np.sin(2.0 * np.pi * freq_p * t)
    elif mode == "inphase":
        s = ramp * np.sin(2.0 * np.pi * freq_p * t)
        out[:, 0] = amp_p * s
        out[:, 1] = amp_r * s
    elif mode == "antiphase":
        s = ramp * np.sin(2.0 * np.pi * freq_p * t)
        out[:, 0] = amp_p * s
        out[:, 1] = -amp_r * s
    elif mode == "indep":
        out[:, 0] = ramp * amp_p * np.sin(2.0 * np.pi * 2.3 * t)
        out[:, 1] = ramp * amp_r * np.sin(2.0 * np.pi * 3.5 * t + 1.1)
    else:
        raise ValueError(f"unknown synthetic swing mode: {mode}")
    return np.ascontiguousarray(out, dtype=np.float64)


def run_trace(spec, half, fixed, drive, tray=EMPTY, *, mpc=False, v22=0, external=None):
    commands, duration = inputs(spec)
    cfg = dict(spec, half=half, fixed=fixed)
    cfg.pop("knots", None)
    ext = np.empty((0, 2), dtype=np.float64) if external is None else np.ascontiguousarray(external, dtype=np.float64)
    end, data = native.drive_trace(
        ".", json.dumps(cfg), commands, duration, mpc, drive, EMPTY if fixed else tray, False, v22, ext
    )
    if not np.isfinite(data).all():
        raise FloatingPointError(spec["id"])
    return native.reasons[end], dict(zip(native.drive_fields, data.T, strict=True))


def replay448_targets(spec, half):
    """Record mpc22-448 free-ball world-frame tray angle trajectory at 50 Hz (clipped to ±0.48)."""
    _, duration = inputs(spec)
    n_steps = (duration + 19999) // 20000
    _, d = run_trace(spec, half, False, EMPTY, EMPTY, mpc=True, v22=448)
    step = 40 if half else 20
    # Sample every 20 ms from actual world-frame deck absolute pitch/roll.
    idx = np.minimum(np.arange(n_steps) * step, len(d["wp"]) - 1)
    ext = np.stack([d["wp"][idx], d["wr"][idx]], axis=1)
    return np.ascontiguousarray(np.clip(ext, -0.48, 0.48), dtype=np.float64)


def select_cases():
    """High-signal driving-arena benchmark covering all Drive-Plan Sec. 3 failure classes."""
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
        if g in ("response", "slope", "cross", "straight", "traverse", "record", "record-flat", "stress"):
            add(s)
        elif g == "motion" and "/center/" in s["id"]:
            add(s)
        elif g == "roll" and s["sport"] and ("-10-" in s["id"] or "-15-" in s["id"]):
            # 10 mm and 15 mm sport repeated/alternating steps, pits, bank flips (straight + 2 counter timings, mirrored)
            add(s)
    return selected


def calibrate():
    """Verify synthetic swing waveforms achieve 3–4 N·m gimbal torque through v7::Servo."""
    pol = policies()
    plan = cases(WEIGHTS / "plan.jsonl.gz")
    # Pick a sport response + a sport slope shoulder + a sport 15mm step
    probe = [
        next(s for s in plan if s["id"] == "response/sport"),
        next(s for s in plan if s["id"] == "slope/sport-2-+1-shoulder"),
        next(s for s in plan if s["id"] == "roll/alternate_step/1-+1-15-0.38-straight-+1"),
    ]
    print("=== Swing torque calibration (amp_p=0.22, amp_r=0.22, fp=2.8Hz, fr=3.2Hz) ===")
    for amp in (0.18, 0.22, 0.26):
        peaks_p, peaks_r, sat_p, sat_r = [], [], [], []
        for s in probe:
            _, dur = inputs(s)
            n_steps = (dur + 19999) // 20000
            for mode in ("roll", "pitch", "indep"):
                ext = swing_waveform(mode, n_steps, amp_p=amp, amp_r=amp)
                _, d = run_trace(s, False, True, pol["sac"][0], external=ext)
                peaks_p.append(abs(d["tau_p"]).max())
                peaks_r.append(abs(d["tau_roll"]).max())
                sat_p.append(d["sat_p"].sum())
                sat_r.append(d["sat_roll"].sum())
        print(
            f"  amp={amp:.2f} rad ({np.rad2deg(amp):.1f} deg): "
            f"max_tau_p={max(peaks_p):.2f} Nm (med={np.median([x for x in peaks_p if x>0.5]):.2f}), "
            f"max_tau_r={max(peaks_r):.2f} Nm (med={np.median([x for x in peaks_r if x>0.5]):.2f}), "
            f"sat_p_ms={max(sat_p):.0f}, sat_r_ms={max(sat_r):.0f}"
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out", nargs="?", type=Path)
    parser.add_argument("--calibrate", action="store_true")
    parser.add_argument("--workers", type=int, default=16)
    parser.add_argument("--modes", nargs="+", default=list(SWING_MODES))
    parser.add_argument("--half", action="store_true")
    parser.add_argument("--amp-p", type=float, default=0.22)
    parser.add_argument("--amp-r", type=float, default=0.22)
    args = parser.parse_args()

    if args.calibrate:
        calibrate()
        return

    assert args.out is not None
    args.out.mkdir(parents=True, exist_ok=True)
    pol = policies()
    chassis = {"ppo": pol["ppo"][0], "sac": pol["sac"][0]}
    specs = select_cases()
    print(f"RL-0 benchmark: {len(specs)} cases, modes={args.modes}, half={args.half}")

    # Precompute replay448 waveforms if requested (parallel across workers)
    replay_map = {}
    if "replay448" in args.modes:
        with ThreadPoolExecutor(args.workers) as pool:
            futs = list(pool.map(lambda s: (s["id"], replay448_targets(s, args.half)), specs))
        replay_map = dict(futs)

    def one(job):
        s, arm, mode = job
        _, dur = inputs(s)
        n_steps = (dur + 19999) // 20000
        if mode == "replay448":
            ext = replay_map[s["id"]]
        elif mode == "level":
            ext = None
        else:
            ext = swing_waveform(mode, n_steps, amp_p=args.amp_p, amp_r=args.amp_r)
        end, d = run_trace(s, args.half, True, chassis[arm], external=ext)
        cap = capture(d, end, True, args.half)
        return dict(
            id=s["id"],
            group=s["group"],
            sport=int(s["sport"]),
            arm=arm,
            mode=mode,
            dt=0.5 if args.half else 1.0,
            gp_deg=round(float(np.rad2deg(abs(d["gp"]).max())), 4),
            gr_deg=round(float(np.rad2deg(abs(d["gr"]).max())), 4),
            **cap,
        )

    jobs = [(s, arm, mode) for s in specs for arm in ("ppo", "sac") for mode in args.modes]
    with ThreadPoolExecutor(args.workers) as pool:
        rows = list(pool.map(one, jobs))

    tag = "half" if args.half else "full"
    save(args.out / f"scores_{tag}.tsv.gz", rows)

    # Print crisp summary table by mode and by group
    print(f"\n=== Summary ({tag}, {len(specs)} cases) ===")
    print(f"{'mode':10s} {'arm':4s} | {'live':>9s} {'tilt':>4s} {'off':>3s} | {'raw_v':>7s} {'raw_w':>7s} | {'p_tau':>5s} {'r_tau':>5s} | {'p_sat':>5s} {'r_sat':>5s} {'w_sat':>5s}")
    for mode in args.modes:
        for arm in ("ppo", "sac"):
            sub = [r for r in rows if r["mode"] == mode and r["arm"] == arm]
            live = sum(r["end"] == "time" for r in sub)
            tilt = sum(r["end"] == "tilt" for r in sub)
            off = sum(r["end"] not in ("time", "tilt") for r in sub)
            # Common live cases for fair MAE comparison
            other = "sac" if arm == "ppo" else "ppo"
            other_live = {r["id"] for r in rows if r["mode"] == mode and r["arm"] == other and r["end"] == "time"}
            common = [r for r in sub if r["end"] == "time" and r["id"] in other_live]
            rv = np.mean([r["raw_v_mae"] for r in common]) if common else float("nan")
            rw = np.mean([r["raw_w_mae"] for r in common]) if common else float("nan")
            pt = max(r["pitch_tau"] for r in sub)
            rt = max(r["roll_tau"] for r in sub)
            ps = sum(r["pitch_sat_ms"] > 0 for r in sub)
            rs = sum(r["roll_sat_ms"] > 0 for r in sub)
            ws = sum(r["wheel_sat_ms"] > 0 for r in sub)
            print(f"{mode:10s} {arm:4s} | {live:4d}/{len(sub):<4d} {tilt:4d} {off:3d} | {rv:7.4f} {rw:7.4f} | {pt:5.2f} {rt:5.2f} | {ps:5d} {rs:5d} {ws:5d}")

    print(f"\n=== By group (live / total, all {len(args.modes)} modes summed) ===")
    groups = list(dict.fromkeys(r["group"] for r in rows))
    print(f"{'group':14s} {'n':>4s} | {'ppo_lvl':>8s} {'sac_lvl':>8s} | {'ppo_all':>9s} {'sac_all':>9s} | {'ppo_448':>8s} {'sac_448':>8s}")
    for g in groups:
        n = sum(1 for s in specs if s["group"] == g)
        def cnt(arm, mode_filter):
            return sum(1 for r in rows if r["group"] == g and r["arm"] == arm and mode_filter(r["mode"]) and r["end"] == "time")
        pl = cnt("ppo", lambda m: m == "level")
        sl = cnt("sac", lambda m: m == "level")
        pa = cnt("ppo", lambda m: True)
        sa = cnt("sac", lambda m: True)
        p4 = cnt("ppo", lambda m: m == "replay448")
        s4 = cnt("sac", lambda m: m == "replay448")
        print(f"{g:14s} {n:4d} | {pl:4d}/{n:<3d} {sl:4d}/{n:<3d} | {pa:4d}/{n*len(args.modes):<4d} {sa:4d}/{n*len(args.modes):<4d} | {p4:4d}/{n:<3d} {s4:4d}/{n:<3d}")


if __name__ == "__main__":
    main()
