"""主计时之外，单独检查极小数对本机推理时间的影响。"""

from pathlib import Path
import sys
import os
import subprocess
import numpy as np
from e6 import check, write
from v61 import run, visible
from v6_eval import models


def diagnose(z):
    os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})
    group = [
        dict(id=f"bench/{i}", spec=dict(seed=0, speed=1.2, **c))
        for i, c in enumerate(
            [
                dict(kind="flat", yaw=0.6),
                dict(kind="route", grade=8, mm=10, length=6),
                dict(kind="step", side="left", mm=10),
            ]
        )
    ]
    rows = []
    for arm, hz, w in models(z / "eval/freeze"):
        if not arm.startswith("rl"):
            continue
        b = run(group, hz, w, record=True, jobs=1)
        check(all(r["end"] == "time" for r in b.rows), arm)
        x = visible(b.data).reshape(-1, 104)
        raw = subprocess.run(
            [z / "latency"], input=w.tobytes() + x.tobytes(), stdout=subprocess.PIPE, check=True
        )
        p = np.frombuffer(raw.stdout, "d").reshape(len(x), 10)
        actions = b.data[:, :, 96:100].reshape(-1, 4)
        check(np.array_equal(p[:, 2:6], actions), "离线推理未复现")
        full = b.trace[:, :: 1000 // hz, 29].ravel()
        t = (np.arange(len(x)) % (16 * hz)) / hz
        tiny = np.any((np.abs(x) < 1e-30) & (x != 0), axis=1)
        for name, mask in [("original", t >= 1), ("prestart", (t >= 1) & (t < 2)), ("motion", t >= 2)]:
            a = p[mask]
            rows.append(
                dict(
                    arm=arm,
                    window=name,
                    n=len(a),
                    tiny=int(tiny[mask].sum()),
                    slow=int((full[mask] > 20).sum()),
                    tiny_slow=int(((full > 20) & tiny & mask).sum()),
                    full_p99=np.percentile(full[mask], 99),
                    replay_p99=np.percentile(a[:, 0], 99),
                    filtered_p99=np.percentile(a[:, 1], 99),
                    max_change=np.max(np.abs(a[:, 2:6] - a[:, 6:10])),
                )
            )
    write(z / "report/latency.tsv", rows)


if __name__ == "__main__":
    diagnose(Path(sys.argv[1]))
