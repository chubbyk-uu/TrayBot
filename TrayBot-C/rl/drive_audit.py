"""只读诊断。先逐项核对原物理步评分，再保存 2 ms 输入和该控制区间末的输出。"""

import argparse
import hashlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from drive_coverage import policies
from drive_run import cases, capture
from drive_suite import WEIGHTS, inputs, native, trace
from v8_archive import read, save

# Keep the bulk 2 ms archive compact. Extra QP and protection fields are
# evaluated at full precision on the targeted replay in drive_phases.py.
FIELDS = native.audit_fields[:native.audit_fields.index("impact_guard")+1]


def baseline():
    for tag, manifest in (("main", "plan"), ("switch", "switch")):
        specs = cases(WEIGHTS / (manifest + ".jsonl.gz"))
        for s in specs:
            cmd, us = inputs(s)
            if us != s["duration_us"] or hashlib.sha256(cmd.astype("<f8")).hexdigest() != s["command_sha256"]:
                raise ValueError(s["id"])
        folder = WEIGHTS / ("switch" if tag == "switch" else "")
        for row in read(folder / "scores.tsv.gz"):
            s = specs[int(row["key"].split("-")[0])]
            if s["id"] != row["id"]:
                raise ValueError(row["id"])
            yield s, dict(row, tag=tag, name=tag + "-" + row["key"])


def validate(row, end, d):
    score = capture(d, end, row["fixed"] == "1", row["dt"] == "0.5")
    for key, value in score.items():
        if isinstance(value, str):
            ok = row[key] == value
        else:
            ok = float(row[key]) == value
        if not ok:
            raise ValueError((row["name"], key, row[key], value))


def load(root, row):
    data = np.load(root / "traces" / (row["name"] + ".npy"), mmap_mode="r", allow_pickle=False)
    return dict(zip((*native.drive_fields, *FIELDS), data, strict=True))


def replay(root, workers):
    root.mkdir()
    (root / "traces").mkdir()
    agents = {"mpc21": None, **policies()}
    jobs = list(baseline())

    def one(job):
        s, row = job
        half = row["dt"] == "0.5"
        fixed = row["fixed"] == "1"
        end, d, a = trace(s, half, fixed, agents[row["arm"]], audit=True)
        validate(row, end, d)
        step = 4 if half else 2
        n = len(d["v"]) // step
        if not np.array_equal(a["t_us"], np.arange(0, len(d["v"]), step) * (2000 // step)):
            raise ValueError("inner clock " + row["name"])
        # Omit only an incomplete final interval from the diagnostic file.
        # Official scores above include the terminal physics frame.
        series = [d[k][step-1::step] for k in native.drive_fields] + [a[k][:n] for k in FIELDS]
        np.save(root / "traces" / row["name"], np.stack(series, dtype="<f4"))
        return row

    rows = []
    for long in (True, False):
        subset = [j for j in jobs if (j[0]["duration_us"] > 60_000_000) == long]
        with ThreadPoolExecutor(min(workers, 3) if long else workers) as pool:
            rows.extend(pool.map(one, subset))
    save(root / "verified.tsv.gz", sorted(rows, key=lambda r: r["name"]))
    print(len(rows), "verified")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=12)
    args = parser.parse_args()
    replay(args.output, args.workers)
