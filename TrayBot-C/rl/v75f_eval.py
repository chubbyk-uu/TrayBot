"""Paired V7.5-F development regression. Keep the original dev set and sensitivity runs separate."""

import json
import sys
from pathlib import Path

import numpy as np
from e6 import REF, check, digest, problems, read, write
from test_v75e import cases
from v74 import engine

D, E = REF / "rl-v75d", REF / "rl-v75e/e4"
ARCHIVE = REF / "rl-v75f"
# Same twelve profiles as the pre-implementation audit. Never used by the policy.
SENSITIVITY = (4, 5, 6, 11, 15, 17, 18, 28, 29, 35, 41, 47)


def frozen(src):
    cfg = json.loads((src / "config.json").read_text())
    check(digest(src / "actor.npy") == cfg["actor"], src)
    return cfg["features"], np.load(src / "actor.npy")


def development():
    return [dict(c, shift=0) for c in cases()]


def neighbors():
    return [
        dict(c, speed=c["speed"] * (1 + pct * 0.01), shift=pct)
        for i, c in enumerate(cases())
        if i in SENSITIVITY
        for pct in (-3, -2, -1, 1, 2, 3)
    ]


def evaluate(plan, flags, weights, out=None):
    sim = engine(flags)
    for half in (False, True):
        for i in range(0, len(plan), 24):
            specs = [dict(c, half=half) for c in plan[i : i + 24]]
            shifts = [s.pop("shift") for s in specs]
            rows, data = sim(specs, weights)
            for s, shift, m, trace in zip(specs, shifts, rows, data, strict=True):
                ident = f"{s['kind']}/{s['seed']}"
                issues = problems(m)
                check(m["pass"] == (not issues), ident)
                if out and not m["pass"]:
                    n = m["counts"]["physics"]
                    k = 1 + half
                    np.savez_compressed(
                        out / f"fail-{s['seed']}-{int(half)}-{shift}.npz",
                        trace=trace[: n : 10 * k],
                    )
                yield {
                    "id": ident,
                    "half": half,
                    "shift": shift,
                    "target": s["speed"],
                    "end": m["end"],
                    "passed": m["pass"],
                    "issues": "|".join(issues),
                    "seconds": m["duration_s"],
                    "speed": m["speed_mae"],
                    "yaw": m["yaw_mae"],
                    "rms": m["ball_rms_mm"],
                    "peak": m["ball_peak_mm"],
                    "stop": m["stop_mae"],
                }


def compare(out, prefix, d, e, f):
    def same(row):
        return (row["id"], str(row["half"]), str(row["shift"]), float(row["target"]))

    check(len(set(map(same, d))) == len(d), "duplicate case")
    pairs = []
    for a, b, c in zip(d, e, f, strict=True):
        check(same(a) == same(b) == same(c), "unpaired")
        dp, ep, fp = [str(t["passed"]) == "True" for t in (a, b, c)]
        pairs.append(
            dict(
                **c,
                d=dp,
                e=ep,
                lost_d=dp and not fp,
                lost_e=ep and not fp,
                gain_d=fp and not dp,
                gain_e=fp and not ep,
                lost_finish="time" in (a["end"], b["end"]) and c["end"] != "time",
            )
        )
    write(out / f"{prefix}.tsv", pairs)
    result = []
    for h in (False, True):
        q = [r for r in pairs if str(r["half"]) == str(h)]
        shared = [r for r in q if r["d"] and r["e"]]
        result.append(
            dict(
                half=h,
                cases=len(q),
                passed=sum(str(t["passed"]) == "True" for t in q),
                finished=sum(t["end"] == "time" for t in q),
                **{
                    k: sum(t[k] for t in q)
                    for k in ("lost_d", "lost_e", "gain_d", "gain_e", "lost_finish")
                },
                fixed=len(shared),
                **{
                    f"fixed_{k}": np.mean([float(t[k]) for t in shared])
                    if shared and all(t["end"] == "time" for t in shared)
                    else None
                    for k in ("speed", "yaw", "rms", "peak")
                },
            )
        )
    write(out / f"{prefix}-summary.tsv", result)
    print(prefix, result)


def baseline(out):
    out.mkdir()
    for name, src in (("D", D), ("E", E)):
        flags, w = frozen(src)
        scores = list(evaluate(development(), flags, w))
        for row, ref in zip(scores, read(src / "roads/scores.tsv"), strict=True):
            for key in ref.keys() - {"arm"}:
                value = row[key]
                check(
                    ("" if value is None else str(value)) == ref[key], (row["id"], key)
                )
        write(out / f"dev-{name}.tsv", scores)
        write(out / f"near-{name}.tsv", list(evaluate(neighbors(), flags, w)))
    for prefix in ("dev", "near"):
        d, e = [read(out / f"{prefix}-{tag}.tsv") for tag in ("D", "E")]
        compare(out, prefix, d, e, e)


if __name__ == "__main__":
    baseline(Path(sys.argv[1]))
