"""用 Stage 2 末批原始记录分解失分，重放驻车并复核锁存时刻。"""

import sys
from pathlib import Path
import json
import numpy as np
from e6 import read, write, check, digest
from v7 import pool, S


def diagnose(model, gate, out):
    out.mkdir()
    verdict = json.loads((gate / "verdict.json").read_text())
    check(len(verdict) == 2 and all(v["sha256"] == digest(model) for v in verdict), "wrong model")
    scores = read(gate / "scores.tsv")
    windows = []
    failures = []
    rest = []
    for half in [False, True]:
        stride = 1 + int(half)
        rows = [r for r in scores if r["half"] == str(half)]
        for group in ("M3", "brake", "slalom"):
            selected = [r for r in rows if r["id"].split("/")[0] == group]
            tally = dict(
                group=group,
                half=half,
                n=len(selected),
                complete=sum(r["end"] == "time" for r in selected),
                passed=sum(r["passed"] == "True" for r in selected),
            )
            for field, limit in [
                ("speed", 0.10),
                ("yaw", 0.10),
                ("stop", 0.05),
                ("rms", 30.0),
                ("peak", 100.0),
            ]:
                tally[field] = sum(bool(r[field]) and float(r[field]) > limit for r in selected)
            failures.append(tally)
        for r in rows:
            if not r["id"].startswith("M3/"):
                continue
            trace = np.load(gate / (r["id"].replace("/", "_") + f"-{int(half)}.npz"))["trace"].astype(float)
            v = trace[4500 * stride : 5800 * stride]
            yaw = trace[7000 * stride : 8500 * stride]
            check(len(yaw) == 1500 * stride and np.allclose(yaw[:, 16], 0.6), "yaw window")
            check(abs(np.abs(v[:, 1] - float(r["target"])).mean() - float(r["speed"])) < 1e-6, r["id"])
            check(abs(np.abs(yaw[:, 2] - 0.6).mean() - float(r["yaw"])) < 1e-6, r["id"])
            windows.append(
                dict(
                    id=r["id"],
                    half=half,
                    speed=r["target"],
                    end=r["end"],
                    v_4_5=v[0, 1],
                    v_5_8=trace[5800 * stride, 1],
                    mean_v=v[:, 1].mean(),
                    mean_yaw=yaw[:, 2].mean(),
                    turn_sat=yaw[:, 4].mean(),
                    turn_diff_Nm=(yaw[:, 6] - yaw[:, 5]).mean(),
                    peak_v=trace[:, 1].max(),
                    end_v=trace[-1, 1],
                )
            )
            if not half and r["id"].split("/")[-1] in ("095", "118", "210"):
                np.savez_compressed(
                    out / (r["id"].replace("/", "_") + ".npz"), trace=trace[::10].astype("f")
                )
        b = pool(1, False, half).rollout(
            np.load(model), False, np.zeros((1, 6400, 4), "f"), np.zeros((1, 7), "f"), 6400, 0, False
        )[0]
        steps = np.flatnonzero(b[:, 159])
        lock = int(steps[0]) if len(steps) else -1
        x = b[:, 2 * S + 8 + 14] * 1000
        check(
            np.isclose(np.hypot(x[-1], 1000 * b[-1, 2 * S + 8 + 15]), verdict[int(half)]["park"]["net_mm"]),
            "park replay",
        )
        rest.append(
            dict(
                half=half,
                first_left=b[1, 18] * 36,
                first_right=b[1, 19] * 36,
                lock_s=0.02 * lock,
                x_lock_mm=x[lock - 1] if lock > 0 else None,
                x8_mm=x[399],
                x16_mm=x[799],
                x128_mm=x[-1],
                local_encoder_mm=b[-1, 150] * 150,
            )
        )
    write(out / "misses.tsv", failures)
    write(out / "windows.tsv", windows)
    write(out / "rest.tsv", rest)
    print(len(scores), "rows, windows and park replay verified")


if __name__ == "__main__":
    diagnose(*map(Path, sys.argv[1:]))
