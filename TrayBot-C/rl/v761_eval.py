"""V7.6-1a 末批标定和双步长固定球复测。"""

import json
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import torch
import v76_native as native
from e6 import ROOT, check, digest, write
from e6_special import fixtures
from manual import commands, frozen, measure
from v41_idle import stick
from v76 import Actor

PARK = 127
MODES = ("fixed_mass", "linear_density")
PROFILES = ("level", "pulse", "follow", "reverse")


def actor(w):
    net = Actor()
    torch.nn.utils.vector_to_parameters(
        torch.from_numpy(w.copy()), net.net.parameters()
    )
    return net.double()


def calibrate(w):
    # Ten training geometries. Mirror symmetry already makes differential output zero.
    net = actor(w)
    x = torch.zeros(10, 134, dtype=torch.double)
    x[:, 125] = torch.arange(10).floor_divide(2) * 0.5 - 1
    x[:, 126] = torch.arange(10) % 2
    x[:, PARK] = 1
    p = net.net[0].weight
    for _ in range(3):
        y = net(x)[:, 0]
        j = torch.stack(
            [torch.autograd.grad(t, p, retain_graph=True)[0][:, PARK] for t in y]
        )
        step = j.T @ torch.linalg.solve(
            j @ j.T + 1e-6 * torch.eye(10, dtype=x.dtype), -y.detach()
        )
        with torch.no_grad():
            p[:, PARK].add_(step)
    v = net.export().astype("f")
    changed = np.flatnonzero(v != w)
    check(
        (changed < 134 * 256).all() and (changed % 134 == PARK).all(),
        "only parked column allowed",
    )
    z = torch.randn(
        512, 134, dtype=x.dtype, generator=torch.Generator().manual_seed(761)
    )
    z[:, PARK] = 0
    np.testing.assert_array_equal(actor(w)(z).detach(), actor(v)(z).detach())
    rows = []
    for name, a in (("ema", w), ("park", v)):
        mu = actor(a)(x).detach().numpy()
        for k, (common, diff) in enumerate(mu):
            rows.append(
                {
                    "arm": name,
                    "height": 630 + 100 * (k // 2),
                    "mode": MODES[k % 2],
                    "common": common,
                    "diff": diff,
                }
            )
    return v, rows


def simulate(w, s, cmd=None):
    if cmd is None:
        cmd = np.zeros((0, 2))
    report, x = native.fixed_eval(str(ROOT), json.dumps(s), w, cmd)
    m = json.loads(report)
    check(m["valid"] and np.isfinite(x).all(), s)
    return m, x


def restart(i):
    seed = 490001000 + i
    c = {"id": f"restart-{i}", "seed": seed, "sport": False, "arena": False}
    rng = np.random.default_rng(seed)
    cmd = np.zeros((12800, 2))
    for j in range(3):
        start = 200 + 4200 * j
        cmd[start : start + 700] = [
            (-1) ** (i + j) * rng.uniform(0.7, 1.2),
            (-1) ** j * rng.uniform(0.25, 0.6),
        ]
    return c, cmd


def make_plan():
    plan = []
    flat = [c for c in fixtures() if c["id"].split("/")[0] in ("M3", "brake", "slalom")]
    check(len(flat) == 69, "flat cases")
    for profile in PROFILES:
        for c in flat:
            plan.append((c["id"], dict(c["spec"], profile=profile), None))
    stand = {"kind": "flat", "speed": 1.2, "test": "stand", "ms": 128000}
    for i, h in enumerate(range(630, 1031, 50)):
        for j, mode in enumerate(MODES):
            seed = 490000000 + (i // 2) * 2 + j if i % 2 else 150000000
            plan.append(
                (f"park/{h}-{mode}", dict(stand, height=h, mode=mode, seed=seed), None)
            )
    for force in (-9, 9):
        plan.append((f"push/{force}", dict(stand, ms=16000, push=force, seed=0), None))
    for c in frozen():
        plan.append(("manual/" + c["id"], c, commands(c)))
    plan.append(
        (
            "manual/pad",
            {"seed": 0, "sport": False, "arena": False, "id": "pad"},
            stick(),
        )
    )
    plan.append(
        (
            "manual/pad-arena",
            {"seed": 0, "sport": False, "arena": True, "id": "pad-arena"},
            stick(),
        )
    )
    for i in range(6):
        c, cmd = restart(i)
        plan.append(("restart/" + c["id"], c, cmd))
    return plan


def evaluate(job, *, pure=False):
    out, arm, w, half, (name, s, cmd) = job
    group = name.split("/")[0]
    manual = cmd is not None
    if manual:
        spec = {
            "kind": "flat",
            "speed": 1.2,
            "seed": s["seed"],
            "sport": s["sport"],
            "arena": s["arena"],
        }
        if group == "manual":
            group = (
                s["id"]
                if s["id"] in ("pad", "pad-arena")
                else ("sport" if s["sport"] else "standard")
            )
    else:
        spec = s
    if pure:
        spec = dict(spec, pure=True)
    profile = s.get("profile", "level")
    m, x = simulate(w, dict(spec, half=half), cmd)
    r = {
        "arm": arm,
        "half": half,
        "group": group,
        "id": name,
        "profile": profile,
        "seed": s["seed"],
        "end": m["end"],
        "seconds": m["duration_s"],
        "tilt": m["max_tilt_deg"],
        "sat": m["saturation_fraction"],
        "net_mm": 1000 * np.linalg.norm(x[-1, 10:12]),
        "max_deck_nm": abs(x[:, 16:18]).max(),
        "max_wheel_nm": abs(x[:, 14:16]).max(),
        "peak_mps": abs(x[:, 6]).max(),
    }
    if manual:
        score = measure(s, arm, half, m, x, cmd)
        for k in (
            "speed",
            "yaw",
            "raw_v",
            "raw_w",
            "stop",
            "issues",
            "passed",
            "torque3",
            "angle1",
        ):
            r[k] = score[k]
        if group == "restart" and m["end"] == "time":
            for i in range(3):
                t = 19000 + 42000 * i
                a = x[t : t + 24000]
                r[f"locked{i}"] = a[:, 25].mean()
                r[f"motion{i}_mm"] = 1000 * np.linalg.norm(a[-1, 10:12] - a[0, 10:12])
    elif group in ("park", "push"):
        if pure:
            latch = np.flatnonzero(x[:, 25])
            if len(latch):
                r["latched_ms"] = int(latch[0])
                start = max(0, latch[0] - 1)
                r["latched_mm"] = 1000 * np.linalg.norm(x[-1, 10:12] - x[start, 10:12])
            if group == "push":
                r["locked_before_push"] = len(x) >= 3000 and bool(x[2999, 25])
        pitch, roll = (
            np.rad2deg(x[19::20][-1200:, :2].std(0)) if len(x) >= 20 else (None, None)
        )
        r.update(
            pitch=pitch,
            roll=roll,
            travel_mm=1000 * m["max_travel_m"],
            locked=x[-1000:, 25].mean(),
            passed=m["end"] == "time"
            and (group == "push" or r["net_mm"] < 10 and pitch < 0.2),
        )
    else:
        if pure and s["speed"] == 3 and m["end"] == "time":
            for key, part in (("launch", x[1999:4499]), ("moving", x[1999:10999])):
                r[key] = abs(part[:, 6] - part[:, 8]).mean()
        r.update(
            target=s["speed"],
            ref_yaw=s.get("yaw", 0),
            speed=m["speed_mae"],
            yaw=m["yaw_mae"],
            stop=m["stop_mae"],
            passed=m["pass"],
        )
        if not half and m["end"] == "time":
            for start, end, col, k, ref in [
                (4500, 5800, 6, "speed", r["target"]),
                (7000, 8500, 7, "yaw", r["ref_yaw"]),
                (15000, 16000, 6, "stop", 0),
            ]:
                check(
                    abs(abs(x[start - 1 : end - 1, col] - ref).mean() - r[k]) < 1e-9, k
                )
    if out is not None and (not r["passed"] or (r.get("target") == 3 and profile == "level")):
        key = f"{arm}-{int(half)}-{profile}-{name.replace('/', '_')}"
        np.savez_compressed(
            out / f"{key}.npz", trace=x[::10].astype("f"), last=x[-500:].astype("f")
        )
    return r


def main(source, out, calibration=calibrate):
    out.mkdir()
    w = np.load(source)
    v, stat = calibration(w)
    np.save(out / "actor.npy", v)
    write(out / "static.tsv", stat)
    print(digest(source), digest(out / "actor.npy"))
    plan = make_plan()
    check(
        len(plan) == 328
        and len({(n, s.get("profile", "level")) for n, s, _ in plan}) == 328,
        "duplicate or incomplete fixed-ball plan",
    )
    jobs = [
        (out, arm, a, h, c)
        for arm, a in [("ema", w), ("park", v)]
        for h in (False, True)
        for c in plan
    ]
    with ThreadPoolExecutor(16) as pool:
        rows = list(pool.map(evaluate, jobs))
    write(out / "scores.tsv", rows, list(dict.fromkeys(k for r in rows for k in r)))
    summary = []
    for key in dict.fromkeys(
        (r["arm"], r["half"], r["profile"], r["group"]) for r in rows
    ):
        part = [
            r for r in rows if (r["arm"], r["half"], r["profile"], r["group"]) == key
        ]
        summary.append(
            dict(
                zip(("arm", "half", "profile", "group"), key),
                count=len(part),
                complete=sum(r["end"] == "time" for r in part),
                passed=sum(r["passed"] for r in part),
                **{
                    k: max((r[k] for r in part if r.get(k) is not None), default=None)
                    for k in (
                        "speed",
                        "yaw",
                        "stop",
                        "net_mm",
                        "pitch",
                        "roll",
                        "tilt",
                        "sat",
                    )
                },
            )
        )
    write(out / "summary.tsv", summary)
    print(len(rows), "fixed-ball trials")


if __name__ == "__main__":
    main(*map(Path, sys.argv[1:]))
