"""Paired Stage 2 gate, drift and unmodified manual-1 replay on frozen weights."""

import json
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import torch
from e6 import ROOT, check, read, write
from manual import commands, frozen, measure
from v7 import native
from v41_idle import stick
from v72_diagnose import parked_spectrum, trace_windows
from v72_gate import gate
from v72_train import BUDGET, stationary
from v73_trim import COMMANDS, cruise
from v74 import EXTENDED, RELATIVE, WORLD, Actor, engine


def replay(c, w, flags, half, cmd):
    spec = {
        "seed": c["seed"],
        "speed": 1.2,
        "kind": "flat",
        "half": half,
        "arena": c["arena"],
        "sport": c["sport"],
        "drive_features": flags,
    }
    raw, x, _ = native.evaluate(str(ROOT), json.dumps([spec]), w, 1, cmd)
    m = json.loads(raw)[0]
    n = (m["counts"]["physics"] + int(half)) // (1 + int(half))
    check(m["valid"] and m["end"] != "numeric" and np.isfinite(x[0, :n]).all(), c)
    return m, x[0, :n]


def manual(source, out, flags, label="v74"):
    w = np.load(source / "actor.npy")
    paths = [(c, commands(c)) for c in frozen()]
    paths.append(({"id": "pad", "arena": True, "sport": False, "seed": 0}, stick()))

    def one(job):
        c, cmd, h = job
        m, x = replay(c, w, flags, h, cmd)
        r = measure(c, "v73" if flags == -1 else label, h, m, x, cmd)
        if m["end"] != "time":
            np.savez_compressed(out / f"{c['id']}-{int(h)}.npz", trace=x[-2000:].astype("f"))
        return r

    with ThreadPoolExecutor(12) as ex:
        rows = list(ex.map(one, [(c, cmd, h) for h in (False, True) for c, cmd in paths]))
    write(out / "manual.tsv", rows)


def compare(out, base):
    paired = []
    for name in ["scores", "manual"]:
        old = read(base / (name + ".tsv"))
        new = read(out / (name + ".tsv"))
        key = "id" if name == "scores" else "case"
        for a, b in zip(old, new, strict=True):
            check(a[key] == b[key] and a["half"] == b["half"], b)
            group = (
                (b["group"] + "-" + b["target"] if b.get("group") == "M3" else b["group"])
                if name == "scores"
                else ("pad" if b[key] == "pad" else "sport" if b["sport"] == "True" else "standard")
            )
            paired.append(
                {
                    "half": b["half"],
                    "case": b[key],
                    "group": group,
                    "old": a["passed"],
                    "new": b["passed"],
                    "old_end": a["end"],
                    "new_end": b["end"],
                }
            )
    write(out / "pairs.tsv", paired)
    for g in sorted({r["group"] for r in paired}):
        for half in ("False", "True"):
            sub = [r for r in paired if r["group"] == g and r["half"] == half]
            print(
                g,
                half,
                len(sub),
                sum(r["old"] == "True" for r in sub),
                sum(r["new"] == "True" for r in sub),
                sum(r["old"] == "False" and r["new"] == "True" for r in sub),
                sum(r["old"] == "True" and r["new"] == "False" for r in sub),
                sum(r["new_end"] != "time" for r in sub),
            )


@torch.no_grad()
def equilibrium(w, flags):
    """Use the same level, straight observation sweep as V7.3."""
    torch.set_num_threads(1)
    actor = Actor(flags)
    torch.nn.utils.vector_to_parameters(torch.from_numpy(w), actor.net.parameters())
    v = np.arange(-370, 371) / 100
    rows = []
    for height in (630, 730, 830, 930, 1030):
        for mode in ("fixed_mass", "linear_density"):
            for c in COMMANDS:
                x = cruise(v, c, height, mode, False)
                x[:, 27] = c / 3
                x[:, 52] = 0
                if flags & 4:
                    x[:, 77] = 0
                if flags & RELATIVE:
                    for k in range(0, 150, 25):
                        if k not in (25, 50) and not (k == 75 and flags & 4):
                            x[:, k + 2] -= np.float32(c)
                        x[:, k + 4 : k + 6] -= np.float32(c * 0.8)
                if flags & EXTENDED:
                    x = np.pad(x, ((0, 0), (0, 2)))
                a = (actor(torch.from_numpy(x)) * 0.5).tanh().numpy()
                torque = np.clip(8 * v + 12 * a[:, 0], -42, 42) - 8 * v
                idx = np.flatnonzero(torque[:-1] * torque[1:] < 0)
                roots = np.r_[
                    v[torque == 0], v[idx] - torque[idx] * 0.01 / (torque[idx + 1] - torque[idx])
                ]
                rows.append(
                    {
                        "height": height,
                        "mode": mode,
                        "ref": c,
                        "torque": torque[370 + round(c * 100)],
                        "nearest": roots[np.argmin(abs(roots - c))] if len(roots) else None,
                    }
                )
    return rows


def run(source, out, base):
    if source.resolve() == (ROOT / "reference/rl-v73/stage2").resolve():
        manual(source, out, -1)
        return
    cfg = json.loads((source / "config.json").read_text())
    flags = cfg["features"]
    stage = cfg["stage"]
    version = "7.5" if flags == WORLD else "7.4"
    if cfg.get("calibrated"):
        check(flags == WORLD and stage == 2 and cfg["grid"] and cfg["wide"], cfg)
        version = "7.5.2" if cfg.get("stabilize") else "7.5.1"
    if cfg.get("version") == "7.5.3":
        from e6 import digest
        from v753 import BASE, compare as compare_weights
        check(version == "7.5.2" and cfg["final_actor"] == "park", cfg)
        check(cfg["parent_ema"] == digest(BASE / "actor.npy") and
              cfg["actor_sha256"] == digest(source / "actor.npy"), "V7.5.3 weights")
        compare_weights(np.load(BASE / "actor.npy"), np.load(source / "actor.npy"))
        version = "7.5.3"
    check(cfg["updates"] == BUDGET[stage] and cfg["version"] == version, cfg)
    evaluate = engine(flags)
    w = np.load(source / "actor.npy")
    if stage == 1:
        out.mkdir()
        write(
            out / "park.tsv",
            [r for h in (False, True) for r in stationary(w, h, True, out, evaluate=evaluate)],
        )
    else:
        gate(source / "actor.npy", out, evaluate=evaluate)
    write(out / "trim.tsv", equilibrium(w, flags))
    write(
        out / "stand.tsv", [r for h in (False, True) for r in stationary(w, h, evaluate=evaluate)]
    )
    if stage == 1:
        return
    trace_windows(source, out, out)
    parked_spectrum(source, out, out, evaluate=evaluate)
    label = "v74b" if cfg.get("wide") or flags & EXTENDED else "v74"
    if flags == WORLD:
        label = "v751" if cfg.get("calibrated") else "v75" if cfg.get("wide") else "v75-world"
    if cfg.get("stabilize"):
        label = "v752-" + cfg["final_actor"]
    if version == "7.5.3":
        label = "v753-park"
    manual(source, out, flags, label)
    compare(out, base)


if __name__ == "__main__":
    run(*map(Path, sys.argv[1:]))
