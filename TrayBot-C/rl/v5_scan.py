"""量化同方差下的实发差值和持续时间。"""

import sys
from pathlib import Path
import numpy as np
from e6 import write, load_plan, check
from v5 import hard, rollout
from v5_probe import rms


def scan(out):
    out.mkdir()
    plan = hard() + load_plan()[:6]
    base = rollout(plan, record=True)
    rows = []
    for rho in (0.0, 0.92):
        for seed in range(71000000, 71000004):
            b = rollout(plan, "active", sigma=0.20, rho=rho, seed=seed, record=True)
            for i, c in enumerate(plan):
                x = b.frames(i)
                n = min(len(base.frames(i)), len(x))
                t = 5600 if i < 4 else 5000
                diff = x[:n, 5:9] - base.frames(i)[:n, 5:9]
                window = diff[t + 200 : t + 500]
                check(len(window) > 0, c)
                cmd = b.data[i, : b.rows[i]["decisions"], 97]
                rows.append(
                    dict(
                        id=c["id"],
                        rho=rho,
                        seed=seed,
                        end=b.rows[i]["end"],
                        passed=b.rows[i]["pass"],
                        raw=rms(cmd),
                        run_ms=10 * len(cmd) / (1 + np.count_nonzero(np.diff(np.sign(cmd)))),
                        impact=rms(window),
                        common=abs(window[:, :2].mean()),
                        sustain=rms(window.mean(0)),
                        stand=rms(diff[500:1500]),
                        stop=rms(diff[15000:]) if n == 16000 else -1,
                        ball=b.rows[i]["ball_rms_mm"],
                        late=b.rows[i]["stop_mae"],
                    )
                )
        a = [list(r.values())[5:] for r in rows if r["rho"] == rho]
        hard_rows = [list(r.values())[5:] for r in rows if r["rho"] == rho and r["id"].startswith("probe/")]
        print(rho, len(a), np.mean(a, axis=0), np.mean(hard_rows, axis=0))
    write(out / "explore.tsv", rows)


if __name__ == "__main__":
    scan(Path(sys.argv[1]))
