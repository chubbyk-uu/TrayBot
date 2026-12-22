"""一次性关闭探索评估。读取指定权重，不自动挑选种子或覆盖旧结果。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import numpy as np
from e6 import ROOT, check, digest, load_plan, native, normalize, write
from manual import bands, frozen, run, measure
from v4 import baseline, load
from vibration import response_tables


def road_table(out, models, halves, cases=None, *, policy="student"):
    if cases is None:
        cases = load_plan()
    check(len(cases) == 48, "需要48场道路")
    rows = []
    for h in halves:
        for label, w in models.items():
            for i in (0, 24):
                group = cases[i : i + 24]
                specs = [dict(normalize(c), half=h) for c in group]
                raw, x, _ = native.e6(str(ROOT), json.dumps(specs), policy, w, 20, 1, False)
                for j, (c, r) in enumerate(zip(group, json.loads(raw), strict=True)):
                    check(r["valid"] and r["end"] != "numeric", c["id"])
                    a = x[j, : r["counts"]["physics"]]
                    check(np.isfinite(a).all(), c["id"])
                    if r["end"] != "time":
                        np.savez_compressed(
                            out / f"{label}-{c['id'].replace('/', '_')}-{int(h)}.npz",
                            trace=a[-4000::5].astype("f"),
                        )
                    rows.append(
                        dict(
                            arm=label,
                            case=c["id"],
                            half=h,
                            passed=r["pass"],
                            end=r["end"],
                            seconds=r["duration_s"],
                            ball=r["ball_rms_mm"],
                            peak=r["ball_peak_mm"],
                            speed=r["speed_mae"],
                            yaw=r["yaw_mae"],
                            stop=r["stop_mae"],
                            offset=np.max(abs(a[:, 12])),
                        )
                    )
    write(out / "roads.tsv", rows)


def driving(out, models, halves, plan, cmd_fn=None, *, policy="student"):
    def one(job):
        label, h, c = job
        cmd = None if cmd_fn is None else cmd_fn(c)
        m, x, _ = run(c, (policy, models[label]), h, cmd, enhanced=True)
        v = measure(c, label, h, m, x, cmd)
        stop = x[-4000:] if v["stop"] is not None else None
        if m["end"] != "time" or v["peak"] > (100 if c["sport"] else 30):
            np.savez_compressed(out / f"{label}-{c['id']}-{int(h)}.npz", trace=x[::10].astype("f"))
        return dict(
            v,
            rest_low=bands(np.rad2deg(stop[:, :2]))[1] if stop is not None else None,
            rest_hf=bands(stop[:, 14:18])[3] if stop is not None else None,
            travel=np.linalg.norm(x[:, 10:12], axis=1).max(),
        )

    with ThreadPoolExecutor(18) as pool:
        rows = list(pool.map(one, [(label, h, c) for h in halves for c in plan for label in models]))
    write(out / "drive.tsv", rows)


def evaluate(out, paths, full=False, half=False):
    out.mkdir()
    models = {label: load(path) for label, path in paths.items()}
    write(out / "models.tsv", [dict(arm=k, sha256=digest(p)) for k, p in paths.items()])
    halves = [False, True] if full else [half]
    if full:
        models["dagger"] = baseline()
        response_tables(
            [(k, 0, p) for k, p in paths.items()]
            + [("dagger", 0, ROOT / "reference/rl-e25g/bounded-1249002.npz")],
            out,
        )
    driving(out, models, halves, frozen())
    road_table(out, models, halves)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("paths", nargs="+")
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--full',action='store_true')
    mode.add_argument('--half',action='store_true')
    args = parser.parse_args()
    paths = {f"m{j}": Path(p) for j, p in enumerate(args.paths)}
    evaluate(args.out, paths, args.full, args.half)
