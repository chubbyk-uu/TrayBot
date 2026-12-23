"""Frozen V7 paired diagnostics. No checkpoint selection or scoring changes."""

import json
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import ROOT, check, read, write
from e6_special import fixtures
from manual import commands, frozen, measure
from v5 import batches
from v41_idle import stick
from v73 import evaluate
from v73_turn import compare as turn
from v74 import EXTENDED, WORLD, engine
from v74_eval import replay


def paired(a, b, traces, manual, hz, versions):
    # Keep the official windows intact. Additional full-prefix diagnostics end
    # at the first termination of either policy, never padding a missing tail.
    key = "case" if manual else "id"
    check(a[key] == b[key] and a["half"] == b["half"], (a, b))
    n = min(len(x) for x in traces)
    row = {
        "case": b[key],
        "half": b["half"],
        "shared_s": n / hz,
        "finished": a["end"] == b["end"] == "time",
        "passed": a["passed"] == b["passed"] == "True",
    }
    for tag, x, ref in zip(versions, traces, (a, b), strict=True):
        x = x[:n].astype(float)
        if manual:
            ball = 1000 * np.linalg.norm(x[:, 2:4], axis=1)
            v, yaw = abs(x[:, 6:8] - x[:, 8:10]).mean(0)
        else:
            ball = x[:, 8]

            def mae(start, end, col, target, x=x):
                t = x[round(start * hz) - 1 : min(n, round(end * hz)) - 1, col]
                return abs(t - float(target)).mean() if len(t) else ""

            v = mae(4.5, 5.8, 0, ref["target"])
            yaw = mae(7, 8.5, 1, ref["ref_yaw"])
        if row["finished"]:
            np.testing.assert_allclose(
                [v, yaw], [float(ref[k]) for k in ("speed", "yaw")], atol=1e-6
            )
        for name, value in {
            "rms": np.sqrt(np.mean(ball**2)),
            "peak": ball.max(),
            "speed": v,
            "yaw": yaw,
            "stop": ref["stop"] if row["finished"] else "",
        }.items():
            row[f"{name}_{tag}"] = value
    return row


def sections(ref, trace, hz):
    ball = trace[:, 8].astype(float)
    total = ball @ ball
    for start, finish in [(0, 6), (6, 9), (9, 11), (11, 16)]:
        dist = ball[start * hz : finish * hz]
        if not len(dist):
            break
        yield {
            "id": ref["id"],
            "half": ref["half"],
            "start": start,
            "end": start + len(dist) / hz,
            "peak_mm": dist.max(),
            "peak_s": start + (dist.argmax() + 1) / hz,
            "rms_mm": np.sqrt(np.mean(dist**2)),
            "share": (dist @ dist) / total if total else 0,
        }


def pad_check(versions, weights, modes, out):
    # The original replay crosses the arena's hill lane. Keep its official result.
    cmd = stick()
    rows = []
    for half in (False, True):
        for arena in (True, False):
            case = {"id": "arena" if arena else "flat", "sport": False, "arena": arena, "seed": 0}
            for version, w, mode in zip(versions, weights, modes, strict=True):
                m, x = replay(case, w, mode, half, cmd)
                r = measure(case, version, half, m, x, cmd)
                crossing = np.flatnonzero(np.linalg.norm(x[:, 2:4], axis=1) > 0.1)
                for name, idx in (
                    ("over100", crossing[0] if crossing.size else None),
                    ("last", len(x) - 1),
                ):
                    for tag, col in (("t", None), ("x", 10), ("y", 11), ("speed", 6), ("ref", 8)):
                        r[f"{name}_{tag}"] = (
                            None
                            if idx is None
                            else ((idx + 1) / 1000 if col is None else x[idx, col])
                        )
                rows.append(r)
    write(out / "pad.tsv", rows)


def run(src, out):
    cfg = json.loads((src / "config.json").read_text())
    flags = cfg["features"]
    vs74 = cfg.get("wide") or flags & EXTENDED or flags == WORLD
    old = ROOT / ("reference/rl-v74/stage2" if vs74 else "reference/rl-v73/stage2")
    versions = ("74", "75" if flags == WORLD else "74b") if vs74 else ("73", "74")
    if cfg.get("calibrated"):
        old = ROOT / "reference/rl-v75/stage2"
        versions = ("75", "751")
    if cfg.get("stabilize"):
        old = ROOT / "reference/rl-v751/stage2"
        versions = ("751", "752-" + cfg["final_actor"])
    if cfg.get("version") == "7.5.3":
        old = ROOT / "reference/rl-v752/stage2"
        versions = ("752", "753")
    modes = (json.loads((old / "config.json").read_text())["features"] if vs74 else -1, flags)
    previous = engine(modes[0]) if vs74 else evaluate
    current = engine(flags)
    weights = [np.load(path / "actor.npy") for path in (old, src)]
    refs = {c["id"]: c["spec"] for c in fixtures()}
    plan = list(zip(read(old / "scores.tsv"), read(src / "scores.tsv"), strict=True))
    rows, segments = [], []
    for half in (False, True):
        for part in batches([p for p in plan if p[0]["half"] == str(half)]):
            specs = [dict(refs[a["id"]], half=half) for a, _ in part]
            runs = [fn(specs, w) for fn, w in zip((previous, current), weights)]
            for i, pair in enumerate(part):
                traces = []
                for (scores, data), ref in zip(runs, pair):
                    r = scores[i]
                    check((r["end"], r["ball_peak_mm"]) == (ref["end"], float(ref["peak"])), ref)
                    traces.append(data[i, : r["counts"]["physics"]])
                hz = 2000 if half else 1000
                rows.append(paired(*pair, traces, False, hz, versions))
                if pair[1]["group"] == "M3" and float(pair[1]["target"]) == 3:
                    segments.extend(sections(pair[1], traces[1], hz))
    paths = {c["id"]: (c, commands(c)) for c in frozen()}
    paths["pad"] = ({"arena": True, "sport": False, "seed": 0}, stick())

    def one(pair):
        a, b = pair
        c, cmd = paths[a["case"]]
        traces = []
        for w, features, ref in zip(weights, modes, pair, strict=True):
            m, x = replay(c, w, features, ref["half"] == "True", cmd)
            check((m["end"], m["ball_peak_mm"]) == (ref["end"], float(ref["peak"])), ref)
            traces.append(x)
        return paired(a, b, traces, True, 1000, versions)

    with ThreadPoolExecutor(12) as ex:
        baseline = read((old if vs74 else ROOT / "reference/rl-v74/base") / "manual.tsv")
        rows.extend(ex.map(one, zip(baseline, read(src / "manual.tsv"), strict=True)))
    plan = read(src / "pairs.tsv")
    for r, p in zip(rows, plan, strict=True):
        check((r["case"], r["half"]) == (p["case"], p["half"]), p)
        r["group"] = p["group"]
    write(out / "shared.tsv", rows)
    write(out / "sections.tsv", segments)
    turn(src, out / "turn.tsv", evaluate=current)
    pad_check(versions, weights, modes, out)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
