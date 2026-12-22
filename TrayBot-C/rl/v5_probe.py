"""V5-0 接口及干预诊断，V5-1 冲击相位扫描。只用开发工况。"""

import argparse
import json
from pathlib import Path
import numpy as np
from e6 import check, load_plan, write
from v5 import rollout, hard, batches, digest, manifest, CAPS


def zero(prior, out):
    frozen = {(r["id"], r["half"]): r for r in map(json.loads, prior.read_text().splitlines())}
    scores = []
    for half in (False, True):
        for group in batches(load_plan() + hard(), 12):
            plan = [dict(c, spec=dict(c["spec"], half=half)) for c in group]
            ref = rollout(plan, record=True)
            z = rollout(plan, "active", record=True)
            for i, r in enumerate(z.rows):
                old = frozen[r["id"], half]
                x = z.frames(i)
                check(digest(x[:, :22]) == old["trace"], ("original trajectory", r["id"], half))
                for key in r.keys() - {"decisions"}:
                    check(r[key] == old["score"][key], (r["id"], key))
                check(
                    r == ref.rows[i] and x[:, :84].tobytes() == ref.frames(i)[:, :84].tobytes(),
                    ("zero", r["id"]),
                )
                solve = x[:: 20 if half else 10, 86]
                scores.append(
                    dict(
                        id=r["id"],
                        half=half,
                        steps=len(x),
                        hash=digest(x[:, :84]),
                        end=r["end"],
                        passed=r["pass"],
                        fallback=r["mpc"]["fallback"],
                        timeout=r["mpc"]["status"]["timeout"],
                        solve99=np.percentile(solve, 99),
                        over6ms=(solve > 6000).sum(),
                    )
                )
    write(out / "zero.tsv", scores)
    print(
        len(scores),
        sum(r["steps"] for r in scores),
        "frames exact",
        sum(r["timeout"] for r in scores),
        "timeouts",
    )


def rms(x):
    return float(np.sqrt(np.mean(x * x)))


def authority(out):
    plan = load_plan() + hard()
    manifest(out / "probe.jsonl", plan)
    saved = []
    for group in batches(plan, 18):
        base = rollout(group, record=True)
        for j, cap in enumerate(CAPS):
            for sign in (-1, 1):
                action = np.eye(3)[j] * cap * 0.5 * sign
                # Open-loop diagnostic schedule, identical for every trial of the same type.
                pulses = []
                for c in group:
                    s = c["spec"]
                    t = (
                        5000
                        if any(k.startswith("push_") for k in s.get("challenge", {}))
                        else 5600
                        if s["kind"] in ("step", "groove") and s["speed"] == 3
                        else 5200
                    )
                    pulses.append(dict(c, spec=dict(s, test_ms=t, test_bias=action.tolist())))
                run = rollout(pulses, "pulse", record=True)
                for i, c in enumerate(pulses):
                    t = c["spec"]["test_ms"]
                    a, b = base.frames(i), run.frames(i)
                    check(np.array_equal(a[:t, :84], b[:t, :84]), c)
                    end = min(t + 1000, len(a), len(b))
                    if end <= t:
                        continue
                    x, y = a[t:end], b[t:end]
                    d = y - x
                    row = dict(
                        id=c["id"],
                        axis=("a", "pitch", "roll")[j],
                        sign=sign,
                        start=t,
                        ms=end - t,
                        end0=base.rows[i]["end"],
                        end1=run.rows[i]["end"],
                        request=action[j],
                        delivered=abs(y[:, 25 + j]).max(),
                        mpc_change=abs(d[:, [28, 30, 31][j]]).max(),
                        peak0=x[:, 0].max(),
                        peak1=y[:, 0].max(),
                        ball_change=abs(d[:, 0]).max(),
                        v_change=abs(d[:, 1]).max(),
                        mae0=abs(x[:, 1] - c["spec"]["speed"]).mean(),
                        mae1=abs(y[:, 1] - c["spec"]["speed"]).mean(),
                        sat=y[:, 4].mean(),
                    )
                    for name, k in [("request", 17), ("limited", 35), ("actual", 5)]:
                        for ax in range(4):
                            row[f"{name}{ax}"] = rms(d[:250, k + ax])
                    saved.append(row)
                    if c["id"] in ("probe/0", "probe/1", "probe/4", "probe/8"):
                        np.savez_compressed(
                            out / f"pulse-{c['id'][-1]}-{j}-{sign}.npz", base=x[:, :39], pulse=y[:, :39]
                        )
                del run
    write(out / "authority.tsv", saved)
    for key in ("a", "pitch", "roll"):
        r = [w for w in saved if w["axis"] == key]
        print(
            key,
            len(r),
            np.median(
                [
                    [
                        w["mpc_change"],
                        max(w["actual" + str(i)] for i in range(4)),
                        w["ball_change"],
                        w["v_change"],
                    ]
                    for w in r
                ],
                0,
            ),
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("op", choices=["zero", "authority"])
    parser.add_argument("--prior", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    args.out.mkdir()
    if args.op == "zero":
        zero(args.prior, args.out)
    elif args.op == "authority":
        authority(args.out)
