"""固定轨迹只改一项代价，再用真实闭环 ±偏置检查方向。"""

import sys
from pathlib import Path
import numpy as np
from e6 import write, check
from v5 import rollout, hard, Batch
from v5_reward import rewards


def sanity(out):
    out.mkdir()
    plan = hard() + [dict(id="steady", spec=dict(kind="flat", speed=1.28, seed=71100000))]
    b = rollout(plan)
    z = rewards(b).sum(1)
    rows = []

    def save(name, values):
        for c, ref, v in zip(plan, z, values, strict=True):
            rows.append(dict(id=c["id"], case=name, task=v[0], risk=v[1], delta=(v - ref).sum()))
        print(name, np.mean((values - z).sum(-1)))

    save("native", z)
    for sign in (-1, 1):
        cases = [
            dict(c, spec=dict(c["spec"], test_ms=0, test_duration=16000, test_bias=[sign * 0.25, 0.0, 0.0]))
            for c in plan
        ]
        run = rollout(cases, "pulse")
        # Pulse mode has no network. Insert measured request into the effort term.
        run.data[:, :, 97] = sign * 0.5
        v = rewards(run).sum(1)
        check((v - z).sum(1).max() < 0, "恒偏置获利")
        save("bias" + str(sign), v)
    for kind in ("slow", "detour", "stop", "drift", "improve", "failure"):
        x = b.data.copy()
        r = [w.copy() for w in b.rows]
        if kind == "slow":
            x[:, 420:490, 101:103] += 0.002
        elif kind == "detour":
            x[:, 460:580, 108] += 0.0015
            for row in r:
                row["road"] = dict(row["road"], on_target=False)
        elif kind == "stop":
            x[:, 1500:, 111] += 0.001
        elif kind == "drift":
            x[:, :150, 113] += 0.10
        elif kind == "improve":
            x[:, 500:680, [101, 102, 104, 105, 106, 112]] *= 0.75
        else:
            for row in r:
                row["end"] = "tilt"
        v = rewards(Batch(r, x, b.trace, 100)).sum(1)
        save(kind, v)
        check(np.all((v - z).sum(1) * (1 if kind == "improve" else -1) > 0), kind)
    write(out / "sanity.tsv", rows)


if __name__ == "__main__":
    sanity(Path(sys.argv[1]))
