"""不选检查点。用原生 Evaluation 评分，再执行更严格的 Stage 2 放行判定。"""

import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from e6 import check, digest, write
from e6_special import fixtures
from v5 import batches
from v72 import evaluate
from v72_train import stationary


def gate(model, out, *, evaluate=evaluate):
    out.mkdir()
    w = np.load(model)
    sizes = {"M3": 30, "slalom": 26, "brake": 13}
    plan = [c for c in fixtures() if c["id"].split("/")[0] in sizes]
    check(Counter(c["id"].split("/")[0] for c in plan) == sizes, "fixtures")
    reports, table, misses, rests = [], [], [], []
    for half in [False, True]:
        stride = 1 + int(half)
        result = []
        for batch in batches(plan):
            rows, data = evaluate([dict(c["spec"], half=half) for c in batch], w)
            for c, r, x in zip(batch, rows, data, strict=True):
                n = r["counts"]["physics"]
                x = x[:n]
                group = c["id"].split("/")[0]
                sc = c["spec"]
                # The public scorer uses the state at the start of each interval.
                # The final post-integration state starts no interval on early termination.
                vel = x[4500 * stride - 1 : min(n, 5800 * stride) - 1, 0].astype(float)
                yaw = x[7000 * stride - 1 : min(n, 8500 * stride) - 1, 1].astype(float)
                check(bool(len(vel)) == (r["speed_mae"] is not None), c)
                check(bool(len(yaw)) == (r["yaw_mae"] is not None), c)
                if len(vel):
                    check(abs(np.mean(abs(vel - sc["speed"])) - r["speed_mae"]) < 1.0e-6, c)
                if len(yaw):
                    check(abs(np.mean(abs(yaw - sc.get("yaw", 0))) - r["yaw_mae"]) < 1.0e-6, c)
                turn = x[7000 * stride : 8500 * stride]
                result.append(
                    {
                        "id": c["id"],
                        "half": half,
                        "group": group,
                        "target": sc["speed"],
                        "ref_yaw": sc.get("yaw", 0),
                        "passed": r["pass"],
                        "end": r["end"],
                        "seconds": r["duration_s"],
                        "speed": r["speed_mae"],
                        "yaw": r["yaw_mae"],
                        "stop": r["stop_mae"],
                        "rms": r["ball_rms_mm"],
                        "peak": r["ball_peak_mm"],
                        "tilt": r["max_tilt_deg"],
                        "sat": r["saturation_fraction"],
                        "mean_v": vel.mean() if len(vel) else None,
                        "mean_yaw": yaw.mean() if len(yaw) else None,
                        "turn_sat": turn[:, 24].mean() if len(turn) else None,
                        "peak_v": x[:, 0].max(),
                        "first_left": x[0, 18],
                    }
                )
                if not r["pass"] or sc["speed"] == 3:
                    np.savez_compressed(
                        out / f"{c['id'].replace('/', '_')}-{int(half)}.npz", trace=x[:: 10 * stride]
                    )
        table.extend(result)
        for group in sizes:
            part = [r for r in result if r["group"] == group]
            counts = {
                "group": group,
                "half": half,
                "n": len(part),
                "complete": sum(r["end"] == "time" for r in part),
                "passed": sum(r["passed"] for r in part),
            }
            for k, lim in [("speed", 0.1), ("yaw", 0.1), ("stop", 0.05), ("rms", 30), ("peak", 100)]:
                counts[k] = sum(r[k] is not None and r[k] > lim for r in part)
            misses.append(counts)
        park = stationary(w, half, True, out, evaluate=evaluate)[0]
        rests.append(park)
        stable = (
            park["end"] == "time"
            and park["duration"] == 128
            and park["net_mm"] < 10
            and park["pitch_deg"] < 0.20
        )
        fast = [r for r in result if r["target"] == 3 and r["group"] == "M3"]
        fast_ok = len(fast) == 10 and all(
            r["passed"] and r["speed"] < 0.10 and r["yaw"] < 0.10 for r in fast
        )
        verdict = {
            "half": half,
            "sha256": digest(model),
            "passed": {r["group"]: r["passed"] for r in misses if r["half"] == half},
            "fast": fast_ok,
            "stable": bool(stable),
            "proceed": bool(stable and fast_ok and all(r["passed"] for r in result)),
        }
        reports.append(verdict)
        print(
            half,
            verdict["passed"],
            "park",
            park["net_mm"],
            park["pitch_deg"],
            "proceed",
            verdict["proceed"],
        )
    for name, rows in [("scores", table), ("misses", misses), ("park", rests)]:
        write(out / (name + ".tsv"), rows)
    (out / "verdict.json").write_text(json.dumps(reports, indent=2) + "\n")


if __name__ == "__main__":
    gate(Path(sys.argv[1]), Path(sys.argv[2]))
