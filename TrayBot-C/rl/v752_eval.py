"""固定末批的扩展回归，严禁根据输出回选权重。"""

import json
import sys
from pathlib import Path

import numpy as np
from e6 import REF, check, digest, write
from e6_special import fixtures
from v5 import batches
from v72_gate import gate
from v72_train import stationary
from v74 import WORLD, engine
from v74_eval import manual, run
from v751 import monitor
from v752 import TOTAL

BASE = REF / "rl-v751/stage2"
FAST = [
    c["spec"]
    for c in fixtures()
    if c["id"].startswith("M3/") and c["spec"]["speed"] == 3
]
evaluate = engine(WORLD)


def parked(w, half, *, evaluate=evaluate):
    plan = [
        dict(s, speed=1.2, test="stand", yaw=0.0, seed=150000000, ms=128000, half=half)
        for s in FAST
    ]
    reports, traces = evaluate(plan, w)
    for spec, m, trace in zip(plan, reports, traces, strict=True):
        x = trace[: m["counts"]["physics"]]
        stride = 20 * (1 + half)
        tail = x[stride - 1 :: stride][-1200:]
        if not len(tail):
            tail = x[-1:]
        net = 1000 * np.linalg.norm(x[-1, 3:5])
        pitch = np.rad2deg(tail[:, 6].std())
        roll = np.rad2deg(tail[:, 7].std())
        yield {
            "half": half,
            "height": spec["height"],
            "mode": spec["mode"],
            "end": m["end"],
            "net": net,
            "pitch": pitch,
            "roll": roll,
            "rms": m["ball_rms_mm"],
            "x5_mm": x[5000 * (1 + half) - 1, 3] * 1000
            if len(x) >= 5000 * (1 + half)
            else None,
            "passed": m["end"] == "time"
            and m["duration_s"] == 128
            and net < 10
            and pitch < 0.2,
        }


def sweep(w, *, evaluate=evaluate):
    plan = []
    for i, speed in enumerate((2.65, 2.8, 2.9, 2.95, 3.0)):
        for h0, seed, count in [(680, 470000000, 8), (630, 471000000, 10)]:
            plan.extend(
                dict(
                    s, speed=speed, height=h0 + 100 * (j // 2), seed=seed + 100 * i + j
                )
                for j, s in enumerate(FAST[:count])
            )
    for k in range(4):
        plan.extend(
            dict(
                s,
                drop=0.03 if k < 2 else 0,
                jitter_us=0 if k < 2 else 1500,
                seed=480000000 + 10 * k + i,
            )
            for i, s in enumerate(FAST)
        )
    check(
        len(plan) == 130
        and len({(s["height"], s["mode"], s["speed"]) for s in plan[:90]}) == 90,
        "speed grid",
    )
    for part in batches(plan):
        reports, traces = evaluate(part, w)
        for s, m, trace in zip(part, reports, traces, strict=True):
            x = trace[: m["counts"]["physics"]]
            yield {
                "height": s["height"],
                "mode": s["mode"],
                "speed": s["speed"],
                "seed": s["seed"],
                "drop": s.get("drop", 0),
                "jitter_us": s.get("jitter_us", 0),
                "end": m["end"],
                "speed_mae": m["speed_mae"],
                "yaw_mae": m["yaw_mae"],
                "rms": m["ball_rms_mm"],
                "peak": m["ball_peak_mm"],
                "v4500": x[4499, 0] if len(x) >= 4500 else None,
                "passed": m["pass"],
            }


def study(src, out):
    out.mkdir()
    files = []
    if src.resolve() == BASE.resolve():
        files = [("old", i, src / f"checkpoint-{i}.npy") for i in (3500, TOTAL)]
    else:
        cfg = json.loads((src / "config.json").read_text())
        check(
            cfg["version"] == "7.5.2"
            and cfg["updates"] == TOTAL
            and digest(src / "actor.npy") == digest(src / f"checkpoint-{TOTAL}.npy"),
            cfg,
        )
        for batch in (3500, 4000, 4500, TOTAL - 100, TOTAL - 50, TOTAL):
            files.append(("ema", batch, src / f"checkpoint-{batch}.npy"))
            files.append(("raw", batch, src / f"raw-{batch}.npy"))
    park, driving, expanded = [], [], []
    for arm, batch, path in files:
        w = np.load(path)
        tag = {"arm": arm, "batch": batch}
        final = arm == "old" or batch == TOTAL
        for half in (False, True) if final else (False,):
            park.extend(dict(**tag, **r) for r in parked(w, half))
        driving.extend(dict(arm=arm, **r) for r in monitor(w, batch))
        if final:
            expanded.extend(dict(**tag, **r) for r in sweep(w))
    for name, rows in [("park10", park), ("driving", driving), ("expanded", expanded)]:
        write(out / (name + ".tsv"), rows)
        print(name, len(rows), sum(row["passed"] for row in rows))


def contrast(src, out):
    """Rebuild the historical diagnostic or evaluate the unsmoothed last Actor."""
    out.mkdir()
    if src.resolve() == BASE.resolve():
        path = src / "checkpoint-3500.npy"
        np.save(out / "actor.npy", np.load(path))
        gate(path, out / "gate", evaluate=evaluate)
        write(
            out / "gate/stand.tsv",
            [
                r
                for half in (False, True)
                for r in stationary(np.load(path), half, evaluate=evaluate)
            ],
        )
        manual(out, out / "gate", WORLD, "diagnostic3500")
    else:
        cfg = json.loads((src / "config.json").read_text())
        check(cfg["version"] == "7.5.2" and cfg["updates"] == TOTAL, cfg)
        cfg["final_actor"] = "raw"
        (out / "config.json").write_text(json.dumps(cfg, indent=2) + "\n")
        np.save(out / "actor.npy", np.load(src / f"raw-{TOTAL}.npy"))
        run(out, out / "gate", BASE)


if __name__ == "__main__":
    fn = {"contrast": contrast, "study": study}[sys.argv[1]]
    fn(*map(Path, sys.argv[2:]))
