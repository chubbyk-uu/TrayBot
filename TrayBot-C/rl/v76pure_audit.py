"""逐局统计实际暴露。旧权重只供场地检查，不进入训练。"""

import argparse
import csv
import gzip
import json
import time
from collections import Counter
from pathlib import Path

import numpy as np
from v76pure_course import QUOTA, STAGES, plan
from v76pure_sample import EMPTY, FIELDS, TRAY, Sampler, metrics, native


def table(path, records):
    with path.open("w") as fp:
        w = csv.DictWriter(fp, fieldnames=records[0].keys(), delimiter="\t", lineterminator="\n")
        w.writeheader()
        w.writerows(records)


def episode(spec, m, partial=False):
    v, w, t = m["v"], m["yaw"], 0.02 * m["age"]
    enter = (m["left"] + m["right"]) > 0
    push = m["push"] > 0
    park = m["parked"] > 0
    rest = (m["raw_v"] == 0) & (m["raw_w"] == 0)
    quiet = (m["ref_v"] == 0) & (m["ref_w"] == 0)
    still = quiet & (abs(v) < 0.02) & (abs(w) < 0.03)
    # Count support loss after initial ground contact, not the reset transient.
    air = ((m["air_left"] + m["air_right"]) > 0) & (t > 0.2)
    stop = (t > 11) & (t <= 13.5)
    slope = spec["task"] == "slope_stop"
    high = np.abs(v) >= 2.5
    hard_turn = (np.abs(w) >= 1.8) & (np.abs(v) >= 1.7)
    response = np.flatnonzero(push if any(spec.get("push", [])) else enter)
    k = int(response[0]) if response.size else len(v)
    d = np.hypot(m["park_dx"], m["park_dy"])
    driving = np.maximum.accumulate(~rest)

    def mean(x):
        return float(x.mean()) if len(x) else ""

    def at(seconds):
        i = int(seconds * 50) - 1
        return float(1000 * d[i]) if i < len(d) and park[i] else ""

    def tail(field):
        if len(v) == 6400:
            return float(np.degrees(m[field][-1200:].std()))
        return ""

    def when(condition):
        at = np.flatnonzero(condition)
        return float(t[at[0]]) if len(at) else ""

    # Require an excursion in the latched frame before looking for the return.
    excursion = np.flatnonzero(park & (d > 0.005) & (np.arange(len(v)) >= k))
    recovery = ""
    if excursion.size:
        j = excursion[0]
        back = np.flatnonzero((d[j:] <= 0.005) & park[j:] & still[j:])
        if back.size and park[j : j + back[0] + 1].all():
            recovery = 0.02 * int(back[0])
    return {
        "seed": spec["seed"],
        "group": spec["group"],
        "task": spec["task"],
        "kind": spec["kind"],
        "height": spec["height"],
        "mode": spec["mode"],
        "deck": spec["deck"],
        "episode": int(m["episode"][0]),
        "steps": len(v),
        "end": "bank" if partial else native.reasons[int(m["end"][-1])],
        "fast": int(high.sum()),
        "full_turn": int(hard_turn.sum()),
        "forward": int((v > 0.2).sum()),
        "backward": int((v < -0.2).sum()),
        "turn_left": int((w > 0.3).sum()),
        "turn_right": int((w < -0.3).sum()),
        "raw_stop": int(rest.sum()),
        "shaped_stop": int(quiet.sum()),
        "still": int(still.sum()),
        "restart": int(((~rest[1:]) & rest[:-1] & park[:-1] & driving[:-1]).sum()),
        "fast_brake": int(
            spec["task"] == "brake"
            and np.any(high & (t >= 10.8) & (t <= 11.1))
            and np.any(stop & (np.abs(m["ref_v"]) < 2.4))
        ),
        "deck_brake_nm": float(m["deck_peak"][stop].max(initial=0)),
        "wheel_peak_nm": float(m["wheel_peak"].max()),
        "tray_peak_nm": float(m["deck_peak"].max()),
        "entry_s": when(enter),
        "entered": int(enter.any()),
        "left": int(m["left"].any()),
        "right": int(m["right"].any()),
        "turn_entry": int((enter & (abs(w) > 0.05) & (abs(m["ref_w"]) > 0.05)).any()),
        "raw_ev": mean(m["raw_ev"]),
        "raw_ew": mean(m["raw_ew"]),
        "ev": mean(m["ev"]),
        "ew": mean(m["ew"]),
        "front": int(m["front"].any()),
        "rear": int(m["rear"].any()),
        "slope_stop": int(slope and np.any(enter & still & (t >= 15))),
        "unloaded": int(air.sum()),
        "brake_rate": float(m["joint_rate"][stop].max(initial=0)),
        "inner_low_ms": int(m["inner_ms"][hard_turn].sum()),
        "air_ms_l": int(m["air_ms_l"][t > 0.2].sum()),
        "air_ms_r": int(m["air_ms_r"][t > 0.2].sum()),
        "loaded_entry": int((m["contact_l"] + m["contact_r"]).any()),
        "parking_16_40": int(slope and len(t) >= 2000 and (enter[-1200:] & still[-1200:]).any()),
        "landed": int((m["touchdown"] * (t > 0.2)).sum()),
        "push_s": when(push),
        "pushed": int(push.any()),
        "event_steps": min(len(v) - k, 40),
        "early_mae": mean(m["ev"][k : k + 10]),
        "recovery_mae": mean(m["ev"][k + 10 : k + 40]),
        "recovery_signed": mean((v - m["ref_v"])[k + 10 : k + 40]),
        "park_steps": int(park.sum()),
        "return_s": recovery,
        "mm16": at(16),
        "mm64": at(64),
        "mm128": at(128),
        "pitch_std": tail("gp"),
        "roll_std": tail("gr"),
        "peak_mm": float(1000 * m["ball_peak"].max()),
        "missing": int(m["missing"].sum()),
        "reacquire": int(
            (
                (m["missing"][:-1] > m["missing"][1:])
                & np.maximum.accumulate(m["missing"][:-1] == 0)
            ).sum()
        ),
    }


def summarize(specs, rows):
    result = []
    for s, lane in zip(specs, rows, strict=True):
        m = metrics(lane)
        boundaries = np.flatnonzero(m["end"]) + 1
        start = 0
        for end in [*boundaries, len(lane)]:
            if end > start:
                result.append(
                    episode(
                        s, {k: v[start:end] for k, v in m.items()}, partial=m["end"][end - 1] == 0
                    )
                )
            start = end
    return result


def audit(stage, out, weights):
    out.mkdir()
    specs = [plan(stage, b, stream=9) for b in range(5)]
    flat = [s for bank in specs for s in bank]
    quota = QUOTA["flat" if stage.endswith("a") else "road"]
    assert Counter(s["group"] for s in flat) == quota
    assert len({s["seed"] for s in flat}) == 240
    with gzip.open(out / "course.jsonl.gz", "wt") as f:
        for s in flat:
            print(json.dumps(s, separators=(",", ":")), file=f)
    stats, elapsed, visits = [], [], []
    tray = EMPTY if stage[0] == "1" else np.zeros(TRAY, np.float32)
    for b, bank in enumerate(specs):
        before = time.monotonic()
        pool = Sampler(bank)
        built = time.monotonic()
        chunks = []
        # Full 128 s budget on both fixed-ball schedules. A short free-ball
        # run checks fixture/optical/reset paths only, with zero tray output.
        batches = 50 if stage[0] == "1" else 4
        for _ in range(batches):
            r = pool.collect(weights, tray)
            if not np.isfinite(r).all():
                raise ValueError("invalid rollout")
            chunks.append(r[..., -len(FIELDS) :].copy())
        done = time.monotonic()
        rows = np.concatenate(chunks, axis=1)
        m = metrics(rows)
        speed = np.digitize(m["v"], [-1.7, -0.1, 0.1, 1.1, 1.7, 2.5])
        yaw = np.digitize(m["yaw"], [-1.8, -0.5, -0.05, 0.05, 0.5, 1.8])
        for g in quota:
            select = [s["group"] == g for s in bank]
            grid = np.bincount((7 * speed[select] + yaw[select]).ravel(), minlength=49)
            visits.extend(
                {"bank": b, "group": g, "v": int(i // 7), "yaw": int(i % 7), "steps": int(n)}
                for i, n in enumerate(grid)
            )
        stats.extend(summarize(bank, rows))
        elapsed.append(
            {
                "bank": b,
                "setup": built - before,
                "rollout": done - built,
                "steps": 48 * batches * 128,
            }
        )
        del pool
    table(out / "timing.tsv", elapsed)
    table(out / "visits.tsv", visits)
    table(out / "episodes.tsv", stats)
    result = []
    for g in quota:
        rows = [s for s in stats if s["group"] == g]
        designs = {(s["height"], s["mode"]) for s in rows}
        assert len(designs) == 10
        steps = sum(s["steps"] for s in rows)
        assert steps == quota[g] * batches * 128
        totals = {
            name: sum(s[name] for s in rows)
            for name in (
                "fast_brake",
                "full_turn",
                "entered",
                "turn_entry",
                "loaded_entry",
                "inner_low_ms",
                "pushed",
                "slope_stop",
                "restart",
            )
        }
        result.append(
            dict(
                group=g,
                lanes=quota[g],
                designs=len(designs),
                steps=steps,
                attempts=len(rows),
                first_arrival=sum(s["entered"] for s in rows if not s["episode"]),
                full_window=sum(s["event_steps"] == 40 for s in rows),
                **totals,
                **Counter(
                    {
                        r: sum(s["end"] == r for s in rows)
                        for r in ("bank", "time", "tilt", "rim", "lost", "fallen", "off_map")
                    }
                ),
            )
        )
    assert sum(s["steps"] for s in visits) == sum(s["steps"] for s in stats)
    table(out / "coverage.tsv", result)
    print(
        stage,
        sum(s["steps"] for s in stats),
        len(stats),
        "attempts",
        sum(s["entered"] for s in stats),
        "entries",
        flush=True,
    )


def first_attempts(specs, rows):
    """Count only the first start, regardless of resets after a rim hit."""
    m = metrics(rows)
    results = []
    for i, spec in enumerate(specs):
        first = m["episode"][i] == 0
        assert first.any() and m["age"][i, 0] == 1
        a = {k: v[i, first] for k, v in m.items()}
        dt = a["dt"].astype(float)
        seconds = dt.sum()
        outcome = int(a["end"][-1])
        results.append(dict(
            seed=spec["seed"], group=spec["group"], task=spec["task"], seconds=seconds,
            end=native.reasons[outcome] if outcome else "bank",
            **{f"reached_{t}": int(seconds >= t - 1e-6) for t in (2, 6, 11, 16)},
            requested_v=max(abs(a["raw_v"]).max(), abs(a["mid_raw_v"]).max()),
            requested_w=max(abs(a["raw_w"]).max(), abs(a["mid_raw_w"]).max()),
            turned=int((abs(a["ref_w"]) > 0.05).any()), pushed=int(a["push"].any()),
            rms_mm=1000 * np.sqrt(np.average(a["ball_rms"] ** 2, weights=dt)),
            peak_mm=1000 * a["ball_peak"].max(),
        ))
    return results


def cold_start(out, weights):
    # Inspect up to 16 s per first start. Long manual tasks are censored here.
    tray = np.zeros(TRAY, np.float32)
    results = []
    for b in range(5):
        bank = plan("2a", b, level=0, stream=9)
        pool = Sampler(bank)
        chunks = [pool.collect(weights, tray, count=100)[..., -len(FIELDS):].copy() for _ in range(8)]
        results.extend(first_attempts(bank, np.concatenate(chunks, axis=1)))
    table(out / "starts.tsv", results)
    summary = []
    for g in (*QUOTA["flat"], "all"):
        r = [x for x in results if g == "all" or x["group"] == g]
        summary.append(dict(
            group=g, starts=len(r), rim=sum(x["end"] == "rim" for x in r),
            seconds_median=np.median([x["seconds"] for x in r]),
            max_v=max(x["requested_v"] for x in r), max_w=max(x["requested_w"] for x in r),
            **{k: sum(x[k] for x in r)
               for k in ("reached_2", "reached_6", "reached_11", "reached_16", "turned", "pushed")},
        ))
    table(out / "start-summary.tsv", summary)
    print("2a level 0", summary[-1])


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--cold-start", action="store_true", help="only probe the first 16 s of 2a level 0")
    p.add_argument("--stages", nargs="+", choices=STAGES, default=["1a", "1b", "2a", "2b"])
    args = p.parse_args()
    args.out.mkdir()
    w = np.load("reference/rl-v76/r-flat/ema.npy")
    if args.cold_start:
        cold_start(args.out, w)
    else:
        for stage in args.stages:
            audit(stage, args.out / stage, w)
