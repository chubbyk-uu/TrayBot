"""V8-0。旧底盘只跑扰动标定和固定轨迹，数据不会写入训练经验池。"""

import argparse
import csv
import math
import time
from collections import Counter
from pathlib import Path

import numpy as np
import torch
import v8_course as course
import v8_sac as sac
from v7 import init
from v8_grade import DESIGNS, panel, setup
from v76pure_audit import table
from v76pure_check import reward_check
from v76pure_reward import score
from v76pure_sample import Sampler, inputs, metrics
from v76tray import frozen_chassis

PROBE = course.SEED + 100_000


def calibration_specs():
    groups = {
        "park": dict(speed=0.0),
        "restart": dict(
            speed=0.0, knots=[[0, 0, 0], [1000, 1.1, 0], [4500, 0, 0], [9000, -1.1, 0], [12500, 0, 0]]
        ),
        "push": dict(speed=0.0, push=[0.45, 0.0], onset_ms=3000),
        "brake": dict(speed=3.0, maneuver="brake"),
        "fast": dict(speed=3.0),
        "turn": dict(speed=3.0, yaw=0.6, maneuver="turn"),
        "step": dict(kind="step", speed=2.5, sharp=True, mm=12.0, start=5.5, length=0.3, side="right"),
        "slope": dict(kind="uphill", grade=20.0, start=2.4, length=7.0),
    }
    for j, (group, kw) in enumerate(groups.items()):
        for i, (h, mode) in enumerate(DESIGNS):
            yield group, setup(h, mode, seed=2_017_010_000 + 10 * j + i, **kw)


def calibrate(out):
    w = frozen_chassis()
    probes = []
    for mode, batch in (("off", 1), ("initial", 1), ("late", 9750)):
        rng = np.random.default_rng(PROBE)
        b = sac.bounds(batch)
        # Fixed mean throughout, constant initial spread logits isolate the physical noise.
        for start in (0, 40):
            kinds, specs = zip(*list(calibration_specs())[start : start + 40])
            n = len(specs)
            normal = rng.standard_normal((n, 800, 4), dtype="f")
            head = np.zeros_like(w)
            f = sac.SIGMA_FRACTION
            head[-2:] = math.log(f / (1 - f))
            data, extra = sac.sample(Sampler(specs), (w, head), normal * (mode != "off"), b)
            u = inputs(data)
            std = torch.from_numpy(extra[..., 2:4])
            act = torch.from_numpy(u["action"][..., :2])
            mu = torch.from_numpy(u["mean"][..., :2])
            gain = extra[..., 0]
            lp = sac.log_prob(act, mu, std.log()).numpy()
            ht = sac.entropy_target(torch.from_numpy(gain), torch.from_numpy(b)).numpy()
            # Common and differential perturbations before and after the command nonlinearity.
            du = 12.0 * ((0.5 * act).tanh() - (0.5 * mu).tanh()).numpy()
            for i, (g, s) in enumerate(zip(kinds, specs)):
                m = metrics(data[i])
                live = m["episode"] == 0
                t = m["age"] * 0.02
                moving = m["raw_v"] != 0.0
                k = live & (
                    (t > 2.5) & (t < 8.0)
                    if g == "push"
                    else (t > 4.5) & (t < 8.0)
                    if g == "restart"
                    else (t > 10.8) & (t < 14.0)
                    if g == "brake"
                    else (t > 5) & (t < 9.0)
                    if g not in ("park",)
                    else t > 1.0
                )
                cruise = live & (t > 5.0) & (t < 9.0)
                steady = k & (abs(m["v"]) < 0.05)

                def avg(v, z=k):
                    return float(np.mean(v[z])) if z.any() else None

                def rms(v):
                    return float(np.sqrt(np.mean(v[k] ** 2))) if k.any() else None

                probes.append(
                    dict(
                        mode=mode,
                        group=g,
                        seed=s["seed"],
                        height=s["height"],
                        mass=s["mode"],
                        end=int(m["end"][live][-1]),
                        duration=live.sum() * 0.02,
                        reached=int(((m["left"] + m["right"] > 0) & live).any()),
                        lock=int((k & (m["parked"] > 0.5)).any()),
                        latch_n=int(np.sum(k & (m["parked"] > 0.5))),
                        driving=int((moving & live & (t >= 9.1) & (abs(m["v"]) > 0.5)).any()),
                        stop_lock=int((live & (t > 14) & (m["parked"] > 0.5)).any()),
                        mean_v=avg(m["v"], cruise),
                        ev=avg(m["ev"]),
                        ew=avg(m["ew"]),
                        sat=avg(m["sat"]),
                        wheel_peak=avg(m["wheel_peak"]),
                        deck_peak=avg(m["deck_peak"]),
                        deck_rate=rms(m["joint_rate"]),
                        gain=avg(gain[i]),
                        calm_gain=avg(gain[i], steady),
                        sigma_c=avg(extra[i, :, 2]),
                        sigma_d=avg(extra[i, :, 3]),
                        delta_c=rms(du[i, :, 0]),
                        delta_d=rms(du[i, :, 1]),
                        target=avg(ht[i]),
                        entropy=avg(-lp[i]) if mode != "off" else None,
                    )
                )
    table(out / "exploration.tsv", probes)
    for mode in ("off", "initial", "late"):
        for g in ("park", "restart", "push", "fast", "turn", "slope"):
            rows = [r for r in probes if r["mode"] == mode and r["group"] == g]
            print(
                mode,
                g,
                "lock",
                sum(r["lock"] for r in rows),
                "full",
                sum(r["end"] == 1 for r in rows),
                "speed",
                np.mean([r["mean_v"] for r in rows if r["mean_v"] is not None]),
            )
            if g in ("park", "restart"):
                assert all(r["lock"] and r["end"] == 1 for r in rows)
                if g == "restart":
                    assert all(r["driving"] for r in rows)
            if g in ("fast", "turn"):
                assert all(r["end"] == 1 and abs(r["mean_v"] - 3) < 0.2 for r in rows)
            if g == "slope":
                assert any(r["reached"] for r in rows)


def coverage(out):
    seen, totals, geometry, maxima = set(), Counter(), {}, Counter()
    for bank in range(course.TOTAL // course.BANK):
        specs = course.plan(bank)
        assert Counter(r["group"] for r in specs) == course.QUOTA
        for r in specs:
            assert r["seed"] not in seen and r["fixed"]
            seen.add(r["seed"])
            key = r["kind"]
            totals[r["group"], key, r["task"]] += 1
            geometry.setdefault(r["group"], Counter())[r["height"], r["mode"]] += 1
            if key in ("wave", "rough", "step", "pit", "route"):
                maxima[key] = max(maxima[key], r["mm"])
            if key == "groove":
                maxima[key] = max(maxima[key], 1000 * r["length"])
            if key in ("uphill", "downhill"):
                maxima[key] = max(maxima[key], r["grade"])
    table(
        out / "quota.tsv",
        [dict(group=k, kind=l, task=m, count=v) for (k, l, m), v in sorted(totals.items())],
    )
    table(
        out / "geometry.tsv",
        [
            dict(group=g, height=h, mode=m, count=c)
            for g, d in geometry.items()
            for (h, m), c in sorted(d.items())
        ],
    )
    assert all(len(d) == 10 for d in geometry.values()) and len(seen) == 9360
    print("coverage", len(seen), dict(maxima))
    return maxima


def rescoring(out):
    rewards = reward_check()
    w = frozen_chassis()
    data = Sampler(
        [setup(830, "fixed_mass", speed=1.2, push=[k, 0.0], onset_ms=5000) for k in (-2.0, 2.0)]
    ).collect(w, count=800)
    for sign, rows in zip((-1, 1), data):
        m = metrics(rows)
        k = slice(250, 290)
        actual = m["ev"][k].copy()
        for name, scale in (("recover", 0.5), ("original", 1.0), ("overshoot", 1.5)):
            m["ev"][k] = actual * scale
            rewards.append(
                dict(item=f"force{sign}_{name}", value=scale, mean_reward=float(score(rows)[k].mean()))
            )
        assert np.all(np.diff([v["mean_reward"] for v in rewards[-3:]]) < 0)
    table(out / "reward.tsv", rewards)
    # Include matched flat controls even when the incline cannot be traversed.
    slopes = list(panel(w, False))
    table(out / "grade.tsv", slopes)
    for s in ("uphill", "downhill", "flat"):
        cases = [r for r in slopes if r["kind"] == s and r["seconds"] == 40]
        print(s, len(cases), "stationary", sum(r["lock_s"] is not None for r in cases))
        assert any(r["reach"] for r in cases)
    for r in slopes:
        if r["mid_mae"] is not None:
            assert 0 <= r["mid_v_reward"] <= 0.97001
        if r["late_speed"] is not None and r["lock_s"] is None:
            assert r["late_park_reward"] == 0


def rehearsal(out):
    # Use only archived development records, never start any later training stages.
    records = Path("reference/rl-v76/pure/joint/road-screen.tsv")
    with records.open() as fp:
        rows = [r for r in csv.DictReader(fp, delimiter="\t") if r["profile"] == "level"]
    low = next(r for r in rows if int(r["park"]) < 18)
    good = next(r for r in rows if int(r["park"]) == 18)
    result = []
    for name, seq, expected in (
        ("one", [low, good], "continue"),
        ("confirmed", [low, low], "stop"),
        ("full", [good, good], "budget"),
    ):
        n = 0
        for r in seq:
            n = n + 1 if int(r["park"]) < int(good["park"]) else 0
        decision = "stop" if n >= 2 else ("budget" if name == "full" else "continue")
        assert decision == expected
        result.append(dict(case=name, previous=seq[0]["park"], last=seq[1]["park"], decision=decision))
    table(out / "rehearsal.tsv", result)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out", type=Path)
    p = ap.parse_args().out
    p.mkdir()
    init(PROBE)
    start = time.monotonic()
    coverage(p)
    rehearsal(p)
    calibrate(p)
    rescoring(p)
    print("seconds", time.monotonic() - start)
