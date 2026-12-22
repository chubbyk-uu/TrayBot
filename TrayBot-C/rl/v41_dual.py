"""V4.1 两条路线共用 E6 计分。每批在内存内对齐共同存活窗口。"""

import argparse
import json
from pathlib import Path

import numpy as np
from e6 import (
    REF,
    ROOT,
    check,
    digest,
    load_plan,
    native,
    normalize,
    public,
    read,
    weights,
    write,
)
from e6_report import match, window
from e6_run import standard
from e6_special import fixtures
from v4 import load

HOME = REF / "rl-v41"


def arms():
    yield "mpc21", "mpc21", weights("mpc21")
    for name, sub, stem, offset in [("D", "final", "start/start-", 3), ("P", "ppo-dev", "ppo/ppo-16-", 0)]:
        for i in range(3):
            path = HOME / f"{stem}{i + offset}.npz"
            key = f"m{i + offset}"
            check(
                digest(path)
                == next(r["sha256"] for r in read(HOME / sub / "models.tsv") if r["arm"] == key),
                key,
            )
            w = load(path)
            check(w[-1] == 2, key)
            for suffix in ("", "-quiet"):
                yield name + str(i + 1) + suffix, "student" + suffix, w


def batch(cases, arm, half=False, bench=False):
    name, policy, w = arm
    specs = [dict(normalize(c), half=half) for c in cases]
    raw, data, times = native.e6(str(ROOT), json.dumps(specs), policy, w, 1 if bench else 20, 1, bench)
    rows = json.loads(raw)
    for r, c, x in zip(rows, cases, data, strict=True):
        r.update(
            arm=name,
            id=c["id"],
            positive_J=sum(r["cost"]["positive_J"]),
            negative_J=sum(r["cost"]["negative_J"]),
        )
        check(
            r["valid"] and r["end"] != "numeric" and np.isfinite(x[: r["counts"]["physics"]]).all(),
            (c, name),
        )
    return rows, data, times


def devcheck(rows):
    for folder, tag, offset in [("final", "D", 3), ("ppo-dev", "P", 0), ("ppo-half", "P", 0)]:
        old = read(HOME / folder / "roads.tsv")
        subset = [r for r in old if r["arm"] in {f"m{i + offset}" for i in range(3)}]
        for r in subset:
            a = tag + str(int(r["arm"][1:]) - offset + 1)
            v = rows[r["case"], a, r["half"] == "True"]
            for k, j in zip(
                ("passed", "end", "ball", "peak", "speed", "yaw", "stop"),
                ("pass", "end", "ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae"),
            ):
                check(
                    (
                        str(v[j]) == r[k]
                        if k in ("passed", "end")
                        else (not r[k] and v[j] in (None, "")) or abs(float(v[j]) - float(r[k])) < 1e-10
                    ),
                    (folder, a, r["case"], k, v[j], r[k]),
                )
        check(len(subset) == (288 if offset else 144), folder)


def evaluate(out, plan, halves):
    out.mkdir()
    (out / "plan.jsonl").write_text("".join(json.dumps(c, sort_keys=True) + "\n" for c in plan))
    full, shared = {}, []
    models = list(arms())
    for half in halves:
        for start in range(0, len(plan), 20):
            block = plan[start : start + 20]
            data = {a[0]: batch(block, a, half)[:2] for a in models}
            for i, c in enumerate(block):
                group = {k: rs[i] for k, (rs, _) in data.items()}
                n = min(r["counts"]["physics"] for r in group.values())
                for a, r in group.items():
                    x = data[a][1][i, : r["counts"]["physics"]]
                    base = dict(
                        id=c["id"],
                        arm=a,
                        half=half,
                        **{"pass": r["pass"]},
                        end=r["end"],
                        complete=all(v["end"] == "time" for v in group.values()),
                        unanimous=all(v["pass"] for v in group.values()),
                        vs_mpc=int(r["pass"]) - int(group["mpc21"]["pass"]),
                        vs_raw=int(r["pass"]) - int(group[a.split("-")[0]]["pass"]),
                    )
                    w = window(r, x, 1 + half)
                    match(r, w)
                    full[c["id"], a, half] = dict(base, **w)
                    shared.append(dict(base, **(window(r, x[:n], 1 + half) if n < len(x) else w)))
                    if r["end"] != "time":
                        np.savez_compressed(
                            out / f"{a}-{int(half)}-{c['id'].replace('/', '_')}.npz",
                            trace=x[-1000 * (1 + half) :: 1 + half].astype("f"),
                        )
            del data
            print(out, half, start, len(block), flush=True)
    write(out / "full.tsv", list(full.values()))
    write(out / "shared.tsv", shared)
    return full


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("suite", choices=["dev", "public", "half", "special", "blind"])
    args = p.parse_args()
    out = args.out / args.suite
    if args.suite == "dev":
        devcheck(evaluate(out, load_plan(), [False, True]))
    elif args.suite == "public":
        evaluate(out, public(), [False])
    elif args.suite == "special":
        evaluate(out, fixtures(), [False])
    elif args.suite == "half":
        changed = {r["id"] for r in read(args.out / "public/full.tsv") if int(r["vs_mpc"])}
        evaluate(out, [c for c in public() if c["id"] in changed or standard(c)], [True])
    else:
        from v41_unseen import frozen

        evaluate(out, frozen(args.out), [False])
