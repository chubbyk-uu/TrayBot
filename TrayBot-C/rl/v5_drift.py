"""仅做归因。屏蔽内存副本的输出行，保留输入、原始模型和评分。"""

from pathlib import Path
import sys
from concurrent.futures import ThreadPoolExecutor
from e6 import write, check
from v5 import rollout
from v5_eval import models


def test(job):
    label, w, axes, half = job
    weights = w.copy()
    for i, name in enumerate("apr"):
        if name not in axes:
            weights[-195:-3].reshape(3, 64)[i] = 0.0
            weights[-3 + i] = 0.0
    c = dict(id="long/stand/01", spec=dict(seed=0, kind="flat", speed=1.2, half=half, test="stand"))
    run = rollout([c], "active", weights=weights, record=True, stand=True, seconds=128, jobs=1)
    x = run.frames(0)[:: 2 if half else 1]
    check(len(x) == 128000 and not x[:, 15:17].any(), label)
    return dict(
        arm=label,
        axes=axes,
        half=half,
        mm=x[-1, 11] * 1000,
        late_mm_s=x[32000:, 1].mean() * 1000,
        ball=run.rows[0]["ball_rms_mm"],
        mean_a=x[32000:, 25].mean(),
        mean_p=x[32000:, 26].mean(),
        mean_r=x[32000:, 27].mean(),
    )


if __name__ == "__main__":
    jobs = [
        (label, w, m, h)
        for label, w in models(Path(sys.argv[1])).items()
        if label.endswith("active")
        for h in (False, True)
        for m in ("apr", "a", "pr")
    ]
    with ThreadPoolExecutor(9) as exe:
        rows = list(exe.map(test, jobs))
    write(Path(sys.argv[2]), rows)
    for r in rows:
        if not r["half"]:
            print(r["arm"], r["axes"], round(r["mm"], 3))
