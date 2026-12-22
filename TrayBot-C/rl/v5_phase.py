"""V5-1。t0 只在仿真结束后用配对轨迹定位，策略不可见。"""

from pathlib import Path
import sys
import numpy as np
from v5 import hard, batches, rollout, manifest
from e6 import check, write


def first(x, t=0):
    idx = np.flatnonzero(np.max(abs(x[t:]), axis=-1) > 1e-8)
    return int(t + idx[0]) if len(idx) else -1


def phase(out):
    out.mkdir()
    plan = []
    for d in range(0, 40, 5):
        for j, c in enumerate(hard()[:8]):
            s = c["spec"].copy()
            if j < 4:
                s["start"] += 0.003 * d
            else:
                s["phase_ms"] = d
            plan.append(dict(id=c["id"] + f"-{d}", spec=s))
    manifest(out / "phase.jsonl", plan)
    flat = rollout(
        [
            dict(
                id="flat",
                spec=dict(c["spec"], start=7.0) if j < 4 else dict(kind="flat", speed=3.0, seed=70100000 + j),
            )
            for j, c in enumerate(hard()[:8])
        ],
        record=True,
    )
    rows = []
    for group in batches(plan, 16):
        base = rollout(group, record=True)
        for hz in (0, 100, 50, 25):
            run = rollout(group, "probe", hz, record=True) if hz else base
            for i, c in enumerate(group):
                z = flat.frames(i % 8)
                b = base.frames(i)
                x = run.frames(i)
                n = min(len(x), len(b), len(z))
                t = first(b[:n, 65:81] - z[:n, 65:81])
                sensor = first(b[:n, 39:47] - z[:n, 39:47])
                check(4900 <= t < 5800 and sensor >= t, (c["id"], t, sensor))
                req = first(x[:, 22:25])
                mpc = first(x[:n, 28:32] - b[:n, 28:32])
                applied = first(x[:n, 5:9] - b[:n, 5:9])
                check(req < 0 or req >= sensor, (c["id"], req, t, sensor))
                check(mpc < 0 or mpc >= req, (c["id"], req, mpc))
                row = dict(
                    id=c["id"],
                    kind=["step", "groove", "step", "groove", "pushx", "pushx", "pushy", "pushy"][i % 8],
                    hz=hz,
                    t0=t,
                    phase=t % 40,
                    sensor=sensor - t,
                    request=req - t if req >= 0 else -1,
                    mpc=mpc - t if mpc >= 0 else -1,
                    actual=applied - t if applied >= 0 else -1,
                    peak=x[t : t + 200, 0].max(),
                    tilt=x[t : t + 200, 3].max(),
                    speed=abs(x[t + 200 : t + 1000, 1] - 3.0).mean(),
                    end=run.rows[i]["end"],
                    passed=run.rows[i]["pass"],
                )
                rows.append(row)
            del run
    write(out / "phase.tsv", rows)
    for hz in (0, 100, 50, 25):
        a = [w for w in rows if w["hz"] == hz]
        print(
            hz,
            *[
                np.percentile([r[key] for r in a], [50, 99, 100])
                for key in ["sensor", "request", "mpc", "actual"]
            ],
            sum(r["actual"] == -1 for r in a),
            np.mean([[r["peak"], r["tilt"], r["speed"]] for r in a], 0),
            sum(r["passed"] for r in a),
        )


if __name__ == "__main__":
    phase(Path(sys.argv[1]))
