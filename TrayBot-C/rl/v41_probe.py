"""对上轮两份手柄纠偏模型做分通道接管，限开发诊断。"""

import sys
from pathlib import Path
import numpy as np
from e6 import REF, load_plan, write
from shadow import collect
from v4 import load, baseline


def probe(dest):
    dest.mkdir()
    rows = []
    for name in ("dagger", "tune", "memory"):
        w = baseline() if name == "dagger" else load(REF / f"manual-1/{name}/policy-2.npz")
        for half in (False, True):
            pair = [
                dict(c, spec=dict(c["spec"], half=half))
                for c in load_plan()
                if c["id"] in ("local/07", "local/08")
            ]
            for start in (None, 4800, 6000):
                arms = [0] if start is None else [1, 2, 3, 4, 8, 12, 15]
                cases = pair * len(arms)
                kw = (
                    {}
                    if start is None
                    else dict(
                        switches=[(start, 200)] * len(cases), teacher_masks=np.repeat(arms, 2).tolist()
                    )
                )
                b = collect(cases, w, 16, **kw)
                for j, (c, r) in enumerate(zip(cases, b.rows, strict=True)):
                    v = b.trajectory(j)
                    t = v["t"] / 1e6
                    y = v["position"][:, 1]
                    ball = 1000 * np.linalg.norm(v["ball"], axis=1)
                    yaw = v["motion"][:, 1]
                    u = v["applied"]
                    sel = (t >= 4.8) & (t < 6)
                    if start is None:
                        np.savez_compressed(
                            dest / f"{name}-{j}-{int(half)}.npz",
                            t=t[::5],
                            y=y[::5],
                            yaw=yaw[::5],
                            ball=ball[::5],
                            u=u[::5],
                        )
                    rows.append(
                        dict(
                            model=name,
                            case=c["id"],
                            half=half,
                            start=start or 0,
                            mask=arms[j // 2],
                            end=r["end"],
                            duration=r["duration_s"],
                            peak=r["ball_peak_mm"],
                            early=ball[sel].max(),
                            offset=np.max(abs(y)),
                            heading6=np.trapezoid(yaw[t < 6], t[t < 6]),
                            diff=np.max(abs(u[sel, 0] - u[sel, 1])) / 2,
                            passed=r["pass"],
                        )
                    )
    write(dest / "switch.tsv", rows)
    print(len(rows))


if __name__ == "__main__":
    probe(Path(sys.argv[1]))
