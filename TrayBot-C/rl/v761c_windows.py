"""同批仿真观测、底盘动作和训练代价的时间窗诊断，仅用于固定球离线复查。"""

import sys
from pathlib import Path

import numpy as np
from e6 import check, write
from v761_train import D, M, S
from v761b_course import pool, road_score
from v761b_eval import roads
from v761c import BASE, recovery_score


def decode(model, w):
    # First episode of each lane uses the original seed. The companion run
    # changes only the longitudinal impulse, never the speed or the road.
    specs = roads()
    out = []
    for remove in [False, True]:
        plan = []
        for _, s in specs:
            no_force = remove and "push_x_Ns" in s.get("challenge", {})
            plan.append(
                dict(
                    s,
                    swing=False,
                    vary=False,
                    challenge={} if no_force else s.get("challenge", {}),
                )
            )
        batch = pool(plan).rollout(6500, w, np.zeros((48, 550, 2), "f"))
        old, new = road_score(batch), recovery_score(batch)
        for j, (name, s) in enumerate(specs):
            longitudinal = "push_x_Ns" in s.get("challenge", {})
            if remove and not longitudinal:
                continue
            x = batch[j]
            m = x[:, M:]
            # Row k holds the state before action k and metrics at its end.
            # Do not splice in samples after an early termination.
            done = np.flatnonzero(m[:, 1])
            limit = done[0] if len(done) else len(x)
            for start, end in [
                (2.0, 4.5),
                (4.5, 5.0),
                (5.0, 5.2),
                (5.2, 5.8),
                (5.8, 7.0),
                (9.5, 11.0),
            ]:
                if limit < round(end * 50):
                    continue
                t = slice(round(start * 50), round(end * 50))
                v = x[t, D]
                ref = x[t, D + 8]
                delta = x[t, 2] - (v - ref)
                a = np.tanh(0.5 * x[t, 2 * S : 2 * S + 2]) * 12
                out.append(
                    {
                        "arm": model,
                        "id": name,
                        "removed": remove,
                        "start": start,
                        "end": end,
                        "speed_signed": (v - ref).mean(),
                        "speed_abs": np.abs(v - ref).mean(),
                        "estimate_bias": delta.mean(),
                        "estimate_mae": np.abs(delta).mean(),
                        "pitch_deg": np.rad2deg(x[t, D + 2] * 0.15).mean(),
                        "common_abs": np.abs(a[:, 0]).mean(),
                        "diff_abs": np.abs(a[:, 1]).mean(),
                        "sat": m[t, 8].mean(),
                        "slew": m[t, 9].mean(),
                        "b_reward": old[j, t].mean(),
                        "c_reward": new[j, t].mean(),
                    }
                )
            if longitudinal:
                check(limit >= 290, name)
                check(bool(np.any(x[:290, D + 12])) != remove, name)
    return out


if __name__ == "__main__":
    data = decode("1b", np.load(BASE)) + decode("1c", np.load(sys.argv[1]))
    write(Path(sys.argv[2]), data)
