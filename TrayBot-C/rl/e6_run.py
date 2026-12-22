"""分批落盘，分析失败可重读，禁止在同一目录重跑。"""

import argparse
import json
from pathlib import Path
import numpy as np
from e6 import MAIN, EXTRA, MODELS, REF, batch, check, digest, public, weights


def simulate(out, plan, arms=MAIN, repeats=1, size=24):
    check(len(set(c["id"] for c in plan)) == len(plan), "工况重复")
    for a in arms:
        weights(a)
    out.mkdir()
    (out / "plan.jsonl").write_text("".join(json.dumps(c, sort_keys=True) + "\n" for c in plan))
    (out / "models.sha256").write_text("".join(f"{digest(REF / f)}  {f}\n" for f in MODELS.values()))
    for i in range(0, len(plan), size):
        block = plan[i : i + size]
        folder = out / f"{i:04d}"
        folder.mkdir()
        for a in arms:
            rows, data, _ = batch(block, a, repeats=repeats)
            (folder / f"{a}.json").write_text(json.dumps(rows, allow_nan=False))
            # Never persist unused storage after a terminal event.
            for r, x in zip(rows, data, strict=True):
                x[r["counts"]["physics"] :] = 0
            np.save(folder / f"{a}.npy", data)
            del data, x
        print(i, len(block), flush=True)
    (out / "complete").write_text(json.dumps(arms))


def half_plan(source):
    selected = set()
    for folder in sorted(source.glob("[0-9]*")):
        rows = [json.loads((folder / f"{a}.json").read_text()) for a in ("mpc21", "dagger", "ppo")]
        for group in zip(*rows, strict=True):
            if len({r["pass"] for r in group}) > 1:
                selected.add(group[0]["id"])
    plan = [dict(c, spec=dict(c["spec"], half=True)) for c in public() if c["id"] in selected or standard(c)]
    check(len(selected) > 0, "缺少公开结果")
    return plan


def standard(c):
    s = c["spec"]
    return c["id"].split("/")[1] == "route" and s["speed"] == 1.2 and s["length"] == 6


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("suite", choices=["public", "half", "blind"])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--source", type=Path)
    arg = parser.parse_args()
    if arg.suite == "public":
        simulate(arg.out, public(), MAIN + EXTRA)
    elif arg.suite == "half":
        simulate(arg.out, half_plan(arg.source))
    else:
        from e6_blind import frozen

        simulate(arg.out, frozen())
