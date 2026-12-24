"""V7.6-S 关闭探索、复核受保护权重及道路、平地。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import check, write
from v76r import center
from v76s_road import BASE, columns
from v761_eval import make_plan
from v761_train import D
from v761b_eval import flat, measure, roads


def load(path):
    w = np.load(path)
    dw = w - np.load(BASE)
    mask = columns().numpy().astype(bool)
    check(
        np.isfinite(w).all()
        and not dw[256 * D :].any()
        and not dw[: 256 * D].reshape(256, D)[:, ~mask].any(),
        "protected weights",
    )
    return center(w)[0]


def screen(folder, batch):
    out = folder / f"screen-{batch}"
    out.mkdir()
    w = load(folder / f"road/actor-{batch}.npy")
    plan = [
        c
        for c in make_plan()
        if c[0].startswith("park/")
        or c[1].get("profile") == "level"
        or (c[0].startswith("brake/") and c[1]["profile"] == "reverse")
    ]
    check(len(plan) == 100, "screen count")
    with ThreadPoolExecutor(10) as workers:
        rows = list(
            workers.map(
                measure, [(None, "S", w, False, "level", n, s) for n, s in roads()]
            )
        )
        f = list(workers.map(flat, [(w, c) for c in plan]))
    for r, (_, s, _) in zip(f, plan, strict=True):
        r["profile"] = s.get("profile", "level")
    write(out / "flat.tsv", f)
    write(out / "roads.tsv", rows, list(dict.fromkeys(k for r in rows for k in r)))

    def passed(q):
        return sum(r["passed"] for r in q)

    fast = [
        r["speed"]
        for r, (_, s, _) in zip(f, plan, strict=True)
        if r["id"].startswith("M3/") and s["speed"] == 3
    ]
    push = [r for r in rows if r["axis"] == "x"]
    stats = {
        "batch": batch,
        "roads": passed(rows),
        "complete": sum(r["end"] == "time" for r in rows),
        "push": passed(push),
        "best_push": min(r["speed"] for r in push if r["speed"] is not None),
        "level": passed(f[:69]),
        "reverse": passed(f[69:82]),
        "park": passed(f[82:]),
        "fast": np.mean(fast) if None not in fast else None,
    }
    write(out / "summary.tsv", [stats])
    print(stats)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("folder", type=Path)
    cli.add_argument("batch", type=int)
    args = cli.parse_args()
    screen(args.folder, args.batch)
