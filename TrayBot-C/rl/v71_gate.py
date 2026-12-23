"""按原生闭环结果核对 Stage 2。两个积分步长分别报告，保留失败局。"""

from collections import Counter
from pathlib import Path
import json
import sys
import numpy as np
from e6 import check, digest, write
from e6_special import fixtures
from v5 import batches
from v7_a import parked
from v7_dev import sample


def gate(model, out):
    weights = np.load(model)
    out.mkdir()
    plan = [c for c in fixtures() if c["id"].split("/")[0] in ("M3", "brake", "slalom")]
    sizes = Counter(c["id"].split("/")[0] for c in plan)
    check(sizes == dict(M3=30, brake=13, slalom=26), sizes)
    allrows = []
    reports = []
    for half in (False, True):
        verdict = {"sha256": digest(model), "half": half}
        counters = Counter()
        fast = []
        for group in batches(plan):
            jobs = [dict(c, spec=dict(c["spec"], half=half)) for c in group]
            rows, trace, _ = sample(jobs, ("v71", 50, weights))
            for c, r, x in zip(group, rows, trace, strict=True):
                spec = c["spec"]
                section = c["id"].split("/")[0]
                n = r["counts"]["physics"]
                if r["pass"]:
                    counters[section] += 1
                if section == "M3" and spec["speed"] == 3.0:
                    fast.append(r["speed_mae"])
                if not r["pass"] or spec["speed"] == 3.0:
                    # Keep all trajectories in the local run, store representative failures with the report.
                    np.savez_compressed(
                        out / f"{c['id'].replace('/', '_')}-{int(half)}.npz", trace=x[:n].astype("f")
                    )
                allrows.append(
                    dict(
                        id=c["id"],
                        half=half,
                        target=spec["speed"],
                        passed=r["pass"],
                        end=r["end"],
                        seconds=r["duration_s"],
                        speed=r["speed_mae"],
                        yaw=r["yaw_mae"],
                        stop=r["stop_mae"],
                        rms=r["ball_rms_mm"],
                        peak=r["ball_peak_mm"],
                        tilt=r["max_tilt_deg"],
                        sat=r["saturation_fraction"],
                    )
                )
        rest = parked(weights, half, out)
        stable = (
            rest["end"] == 1 and rest["duration"] == 128 and rest["net_mm"] < 10 and rest["pitch_deg"] < 0.2
        )
        fast_ok = len(fast) == 10 and all(v is not None and v < 0.1 for v in fast)
        verdict.update(
            passed={k: counters[k] for k in sizes},
            high_speed_mae=fast,
            park=rest,
            proceed=bool(counters == sizes and stable and fast_ok),
        )
        reports.append(verdict)
        print(
            "half",
            half,
            verdict["passed"],
            "fast",
            fast,
            "park",
            rest["duration"],
            rest["net_mm"],
            rest["pitch_deg"],
            "proceed",
            verdict["proceed"],
        )
    write(out / "scores.tsv", allrows)
    (out / "verdict.json").write_text(json.dumps(reports, indent=2, allow_nan=False, default=float) + "\n")


if __name__ == "__main__":
    gate(*map(Path, sys.argv[1:]))
