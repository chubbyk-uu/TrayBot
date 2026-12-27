"""只使用开发入口。表格按固定顺序落盘，便于在新进程逐字节复核。"""

import argparse
import hashlib
import json
import shutil
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np
from v8_archive import read, save, seal, sha
from v8_baseline import fixed30, tray_weights
from v8_grade import panel
from v76pure_eval import summary as fixed_summary
from v76pure_sample import CHASSIS, STOP_CHASSIS
from v76tray_eval import cases
from v76tray_eval import evaluate as free_eval
from v76tray_eval import summarize as free_summary
from v761_eval import evaluate, make_plan
from v761b_eval import measure, roads


def weights(sac, ppo, out):
    # This function only looks at training clocks, seeds and digests. No screening scores.
    roots = {"sac": sac, "ppo": ppo}
    times = {name: read(root / "time.tsv") for name, root in roots.items()}
    for name, root in roots.items():
        assert not (root / "error.txt").exists()
        cfg = json.loads((root / "config.json").read_text())
        assert cfg["method"] == name and not cfg["smoke"]
        mark = json.loads((root / "stage-9750.json").read_text())
        assert mark["steps"] == 59904000 and mark["ema_sha256"] == sha(root / "ema.npy")
        assert [int(row["batch"]) for row in times[name]] == list(range(50, 9751, 50))
        assert all(int(row["steps"]) == int(row["batch"]) * 6144 for row in times[name])
        assert all(
            float(b["elapsed"]) > float(a["elapsed"]) for a, b in zip(times[name], times[name][1:])
        )
        assert mark["elapsed"] == float(times[name][-1]["elapsed"])
    for name in ("course.jsonl", "initial.npy"):
        assert sha(sac / name) == sha(ppo / name)
    shared = min(float(rows[-1]["elapsed"]) for rows in times.values())
    summary = []
    for name, root in roots.items():
        chosen = max(int(r["batch"]) for r in times[name] if float(r["elapsed"]) <= shared)
        for mode, j in (("steps", 9750), ("clock", chosen)):
            r = times[name][j // 50 - 1]
            a = root / f"{j:05d}" / "ema.npy"
            if mode == "steps":
                assert sha(a) == sha(root / "ema.npy")
            dest = out / f"{name}-{j}.npy"
            if not dest.exists():
                shutil.copyfile(a, dest)
            assert sha(dest) == sha(a)
            summary.append(
                dict(
                    method=name, budget=mode, common_limit_s=shared, model=dest.name, sha256=sha(a), **r
                )
            )
    save(out / "budgets.tsv", summary)
    seal(out)


def average(items, k):
    values = [r[k] for r in items if r[k] is not None]
    return float(np.mean(values)) if values else None


def evaluate_all(path, out, traces=None):
    w = np.load(path)
    assert w.dtype == np.float32 and w.shape in ((CHASSIS,), (STOP_CHASSIS,)) and np.isfinite(w).all()
    tray = tray_weights()[-1]
    out.mkdir()
    if traces:
        traces.mkdir(parents=True)
        for kind in ("flat", "free", "roads"):
            (traces / kind).mkdir()

    def folder(kind):
        return traces / kind if traces else None

    flat, road, free, grade, results = [], [], [], [], []
    with ThreadPoolExecutor(20) as pool:
        for h in (False, True):
            fixed = list(
                pool.map(
                    partial(evaluate, pure=True), [(folder("flat"), "ema", w, h, c) for c in make_plan()]
                )
            )
            tests = list(
                pool.map(
                    measure,
                    [
                        (folder("roads"), "ema", w, h, p, n, dict(s, pure=True))
                        for p in ("level", "follow")
                        for n, s in roads()
                    ],
                )
            )
            hybrid = list(pool.map(free_eval, [(folder("free"), "ema", w, tray, h, c) for c in cases()]))
            slopes = list(panel(w, h))
            assert (len(fixed), len(tests), len(hybrid), len(slopes)) == (328, 96, 193, 360)
            flat.extend(fixed)
            road.extend(tests)
            free.extend(hybrid)
            grade.extend(slopes)
            r = fixed_summary(fixed)
            for p in ("level", "follow"):
                group = [v for v in tests if v["profile"] == p]
                r[p + "_road"] = sum(v["passed"] for v in group)
                r[p + "_complete"] = sum(v["end"] == "time" for v in group)
            r.update(
                {
                    "hybrid_" + k: v
                    for k, v in free_summary(hybrid, False).items()
                    if k not in ("half", "arm", "proceed")
                }
            )
            ids = set(fixed30(h))
            cohort = [v for v in hybrid if v["id"] in ids]
            assert len(cohort) == 30
            r["fixed30_time"] = sum(v["end"] == "time" for v in cohort)
            r["fixed30_valid"] = sum(v["rms"] is not None for v in cohort)
            r["fixed30_rms"] = average(cohort, "rms")
            for name, subset in [
                ("flat", [v for v in hybrid if v["group"] in ("M3", "brake", "slalom")]),
                ("all", [v for v in hybrid if v["group"] == "road"]),
                ("complete", [v for v in hybrid if v["group"] == "road" and v["end"] == "time"]),
                ("passed", [v for v in hybrid if v["group"] == "road" and v["passed"]]),
            ]:
                r["hybrid_" + name + "_rms"] = average(subset, "rms")
            results.append(r)
            print(
                path.name,
                h,
                r["level"],
                r["park"],
                r["speed"],
                r["level_road"],
                r["hybrid_road"],
                r["fixed30_time"],
                r["fixed30_rms"],
                flush=True,
            )
    for name, rows in (("flat", flat), ("roads", road), ("free", free), ("slope", grade)):
        save(out / f"{name}.tsv.gz", rows)
    save(out / "summary.tsv.gz", results)
    (out / "inputs.json").write_text(
        json.dumps(
            dict(
                ema=sha(path),
                hybrid_f32=hashlib.sha256(tray.tobytes()).hexdigest(),
                fixed30={str(h): fixed30(h) for h in (False, True)},
            ),
            indent=2,
        )
        + "\n"
    )
    seal(out)


def compare(one, two):
    files = sorted([p.name for p in one.iterdir() if p.is_file()])
    assert files == sorted(p.name for p in two.iterdir() if p.is_file())
    assert set(files) == {
        "inputs.json",
        "flat.tsv.gz",
        "roads.tsv.gz",
        "free.tsv.gz",
        "slope.tsv.gz",
        "summary.tsv.gz",
        "SHA256SUMS",
    }
    for name in files:
        assert (one / name).read_bytes() == (two / name).read_bytes(), name
        print(sha(one / name), name, sep="  ")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    op = parser.add_subparsers(dest="cmd", required=True)
    for key, fields in (
        ("budgets", ["sac", "ppo", "out"]),
        ("eval", ["model", "out"]),
        ("compare", ["one", "two"]),
    ):
        p = op.add_parser(key)
        for k in fields:
            p.add_argument(k, type=Path)
        if key == "eval":
            p.add_argument("--traces", type=Path)
    a = parser.parse_args()
    if a.cmd == "budgets":
        a.out.mkdir()
        weights(a.sac, a.ppo, a.out)
    elif a.cmd == "eval":
        evaluate_all(a.model, a.out, a.traces)
    else:
        compare(a.one, a.two)
