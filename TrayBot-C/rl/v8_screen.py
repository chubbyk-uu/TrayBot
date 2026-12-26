"""开发场关探索抽检。使用固定的 EMA 时间点，不向回放池写入轨迹。"""

import json
from concurrent.futures import ThreadPoolExecutor
from functools import partial

import numpy as np
import torch
from v8_grade import DESIGNS, rollout, setup
from v76pure_eval import monitor, save, summary
from v76pure_sample import inputs, metrics, native
from v761_eval import evaluate, make_plan
from v761b_eval import measure, roads


@torch.no_grad()
def values(critic, data):
    if critic is None:
        return {}
    x = inputs(data)
    state = torch.from_numpy(x["state"]).cuda()
    action = (0.5 * torch.from_numpy(x["action"][:, :2]).cuda()).tanh()
    q1, q2 = critic(state, action)
    pair = torch.stack((q1, q2))
    if not torch.isfinite(pair).all().item():
        raise FloatingPointError("nonfinite development Q")
    return dict(
        q_mean=float(pair.mean()), q_max=float(pair.abs().max()), q_gap=float((q1 - q2).abs().mean())
    )


def fast_probe(w, critic=None):
    specs = [
        setup(
            h,
            m,
            speed=0.0 if name == "park" else 3.0,
            yaw=0.6 if name == "turn" else 0.0,
            maneuver="turn" if name == "turn" else "straight",
            seed=2016001000 + i,
        )
        for name in ("park", "turn")
        for i, (h, m) in enumerate(DESIGNS)
    ]
    specs.extend(
        [
            setup(h, m, kind, grade=g, length=7.0, start=2.4, seed=2016002000 + i)
            for i, (h, m) in enumerate(DESIGNS)
            for kind, g in (("uphill", 20), ("downhill", 20))
        ]
    )
    for i, (s, data) in enumerate(zip(specs, rollout(specs, w), strict=True)):
        m = metrics(data)
        live = m["episode"] == 0
        n = int(live.sum())
        after = live & (m["age"] >= 250) & (m["age"] <= 450)
        x = data[live, :134]
        region = "park" if i < 10 else "turn" if i < 20 else s["kind"]
        yield dict(
            kind=region,
            mode=s["mode"],
            height=s["height"],
            end=native.reasons[int(m["end"][n - 1])],
            time=n * 0.02,
            latch=int(m["parked"][live].any()),
            final_lock=int(m["parked"][n - 1]),
            entry=int(((m["left"] + m["right"] > 0) & live).any()) if i >= 20 else None,
            mean_v=float(m["v"][after].mean()) if n >= 450 else None,
            mean_yaw=float(m["yaw"][after].mean()) if n >= 450 else None,
            mae=float(m["ev"][after].mean()) if n >= 450 else None,
            max_v=float(abs(m["v"][live]).max()),
            sat=float(m["sat"][live].mean()),
            hold_sat=float((m["sat"][live] > 0.99).mean()),
            net_mm=float(1000 * np.hypot(m["x"][n - 1], m["y"][n - 1])),
            max_x=float(abs(x).max()),
            final_mae=float(abs(m["v"][max(0, n - 50) : n]).mean()),
            **values(critic, data[live]),
        )


def mean(rows, k):
    vals = [r[k] for r in rows if r[k] is not None]
    return float(np.mean(vals)) if vals else None


def check(path, w, batch, quick=False, critic=None):
    path.mkdir(exist_ok=True)
    probes = list(fast_probe(w, critic))
    save(path / "probe.tsv", probes)
    info = dict(batch=batch)
    for kind in ("park", "turn", "uphill", "downhill"):
        sub = [r for r in probes if r["kind"] == kind]
        info.update(
            {
                kind + "_full": sum(r["end"] == "time" for r in sub),
                kind + "_latch": sum(r["latch"] for r in sub),
                kind + "_reach": sum(r["entry"] or 0 for r in sub),
                kind + "_v": mean(sub, "mean_v"),
                kind + "_sat": mean(sub, "sat"),
            }
        )
    info["stationary_lock"] = sum(
        r["kind"] == "park" and r["end"] == "time" and r["final_lock"] and r["final_mae"] < 0.02
        for r in probes
    )
    if critic is not None:
        info["q_probe_max"] = max(r["q_max"] for r in probes)
    if not quick:
        with ThreadPoolExecutor(20) as pool:
            flat = list(
                pool.map(
                    partial(evaluate, pure=True),
                    [(None, "ema", w, False, c) for c in make_plan() if monitor(c)],
                )
            )
            dev = list(
                pool.map(
                    measure,
                    [(None, "ema", w, False, "level", n, dict(s, pure=True)) for n, s in roads()],
                )
            )
        save(path / "flat.tsv", flat)
        save(path / "road.tsv", dev)
        info.update(summary(flat))
        info.update(
            road=sum(r["passed"] for r in dev),
            complete=sum(r["end"] == "time" for r in dev),
            latched=sum(r["locked"] > 0.5 for r in flat if r["group"] == "park" and r["end"] == "time"),
        )
    (path / "screen.json").write_text(json.dumps(info, indent=2, allow_nan=False, default=float) + "\n")
    return info


def severe(info):
    if info.get("q_probe_max", 0) > 1000.0:
        return "development Q divergence"
    if info["park_full"] == 0 or info.get("park_completed", 1) == 0:
        return "no sustained stand"
    if info["park_latch"] == 0 or info.get("latched", 1) == 0:
        return "parking lock collapsed"
    if info["stationary_lock"] == 0 and abs(info["park_v"] or 0.0) > 0.2:
        return "latched but no effective stand"
    if max(info["turn_sat"], info["park_sat"]) > 0.8:
        return "sustained wheel saturation"
    if info["batch"] >= 1550 and info["turn_full"] == 0 and info["complete"] == 0:
        return "no driving or road completions"
    return ""
