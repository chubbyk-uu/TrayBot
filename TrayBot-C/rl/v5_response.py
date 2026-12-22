"""关闭探索重跑相位表。用同一策略的延后冲击对照剔除常驻组预偏置。"""

from pathlib import Path
import json, sys
import numpy as np
from e6 import REF, write, check
from v5 import rollout, batches
from v5_eval import models
from v5_phase import first


def response(folder, out):
    plan = [json.loads(line) for line in (REF / "rl-v5/phase.jsonl").read_text().splitlines()]
    twin = [
        dict(
            id=c["id"],
            spec=dict(c["spec"], start=7.0) if j < 4 else dict(kind="flat", speed=3.0, seed=70100000 + j),
        )
        for j, c in enumerate(plan[:8])
    ]
    rows = []
    for label, w in models(folder).items():
        if label == "gate":
            continue
        mode = label.split("-")[-1] if w is not None else "native"
        delayed = rollout(twin, mode, weights=w, record=True)
        for group in batches(plan, 16):
            run = rollout(group, mode, weights=w, record=True)
            for i, c in enumerate(group):
                x = run.frames(i)
                y = delayed.frames(i % 8)
                n = min(len(x), len(y))
                d = x[:n] - y[:n]
                t = first(d[:, 65:81])
                sense = first(d[:, 39:47])
                req = first(d[:, 22:25])
                check(4900 <= t < 5800 and sense >= t and (req < 0 or req >= sense), c)
                p = x[t : t + 200]
                z = x[t + 200 : t + 1000]
                rows.append(
                    dict(
                        arm=label,
                        id=c["id"],
                        t0=t,
                        sense=sense - t,
                        response=req - t if req >= 0 and req < t + 200 else -1,
                        prior=np.max(abs(x[t - 200 : t, 22:25])),
                        peak=p[:, 0].max(),
                        tilt=p[:, 3].max(),
                        speed=abs(z[:, 1] - 3.0).mean() if len(z) == 800 else None,
                        end=run.rows[i]["end"],
                        passed=run.rows[i]["pass"],
                    )
                )
        a = [r for r in rows if r["arm"] == label]
        print(
            label,
            sum(r["passed"] for r in a),
            sum(r["response"] < 0 for r in a),
            np.mean([r["peak"] for r in a]),
        )
    write(out, rows)


if __name__ == "__main__":
    response(*map(Path, sys.argv[1:]))
