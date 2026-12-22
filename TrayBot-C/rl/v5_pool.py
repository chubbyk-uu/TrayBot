"""V5 每组 12 局，保留原生全长和停车。按用途分开种子。"""

import json
from pathlib import Path
import sys
import numpy as np
from v5 import rollout, batches, manifest


def pool(start, n):
    plan = []
    for idx in range(n):
        seed = start + idx
        r = np.random.default_rng(seed)
        u = r.uniform
        side = r.choice(["left", "right"])
        sign = r.choice([-1.0, 1.0])
        j = idx % 12
        s = dict(seed=seed, speed=u(0.85, 2.55), kind="flat")
        family = "regular"
        if j == 1:
            s.update(maneuver="brake")
        if j == 2:
            s.update(maneuver=r.choice(["turn", "slalom"]), yaw=sign * u(0.25, 0.48))
        if 3 <= j <= 6:
            step = j < 5
            family = "step" if step else "groove"
            s.update(
                kind=family,
                side=side,
                sharp=True,
                speed=u(2.5, 3),
                mm=u(7, 24) if step else u(28, 50),
                start=u(5.1, 6.85),
                length=u(0.16, 0.34),
            )
        if j in (7, 8):
            family = "grip"
            s.update(
                kind="rough" if j == 7 else "wave",
                speed=u(1.1, 2.65),
                mm=u(7, 22),
                challenge=dict(wheel_mu=0.1 if j == 7 else u(0.1, 0.22)),
            )
        if j in (9, 10):
            family = "push"
            axis = "x" if j == 9 else "y"
            s.update(speed=u(1.5, 3), challenge={f"push_{axis}_Ns": sign * u(3.8, 8.8)})
        if j == 11:
            family = "load"
            s.update(
                kind="route",
                speed=u(1.0, 1.8),
                mm=u(6, 14),
                grade=u(6, 15),
                length=5.0,
                challenge=dict(payload_kg=u(0.3, 4)),
            )
        plan.append(dict(id=f"{family}/{seed}", spec=s))
    return plan


def collect(out):
    out.mkdir()
    for split, seed, n in [("warm", 72000000, 480), ("check", 73000000, 144)]:
        plan = pool(seed, n)
        manifest(out / (split + ".jsonl"), plan)
        rows = []
        data = []
        for j, group in enumerate(batches(plan)):
            b = rollout(group, "active", sigma=0.2, rho=0.0, seed=seed + 50000 + j)
            rows.extend(b.rows)
            data.append(b.data)
        np.save(out / (split + ".npy"), np.concatenate(data))
        (out / (split + ".json")).write_text(json.dumps(rows))
        print(
            split,
            {
                k: (
                    sum(r["end"] != "time" for r in rows if r["id"].startswith(k)),
                    sum(r["pass"] for r in rows if r["id"].startswith(k)),
                )
                for k in ("regular", "step", "groove", "push", "grip", "load")
            },
        )


if __name__ == "__main__":
    collect(Path(sys.argv[1]))
