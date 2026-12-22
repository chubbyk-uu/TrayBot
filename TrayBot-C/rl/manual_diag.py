"""手柄故障复现。通道接管仅用于定位，不能当作学生成绩。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import numpy as np
from manual import commands, frozen, measure, policies, run, write


def investigate(out, sport=False):
    out.mkdir()
    arms = policies()
    real = frozen()[0]
    branches = []
    for label in ["dagger", "ppo", "seed1", "seed3"]:
        for h in [False, True]:
            for raw in [False, True]:
                for enhanced in [False, True]:
                    branches.append((real, label, h, raw, enhanced, 0, False))
    for case in (real, dict(real, id="straight", arena=False)):
        for h in [False, True]:
            for mask in (0, 1, 2, 3, 4, 8, 12, 15):
                for hold in [False, True] if mask else [False]:
                    branches.append((case, "dagger", h, False, True, mask, hold))

    for c in frozen():
        if c["sport"] or c["id"] in ("long-0", "mixed-0"):
            for mask in (0, 1, 2, 3, 4, 8, 12, 15):
                branches.append((c, "dagger", False, False, True, mask, False))

    def one(job):
        c, label, h, raw, enhanced, mask, hold = job
        cmd = commands(c)
        if c["id"] == "straight":
            cmd[:, 1] = 0
        t = {"stick": 12000, "straight": 6000}.get(c["id"], 0)
        m, x, _ = run(
            c,
            arms[label],
            h,
            cmd,
            raw=raw,
            enhanced=enhanced,
            mask=mask,
            hold=hold,
            start_ms=t,
            shadow=True,
        )
        if enhanced and not raw and not mask and label == "dagger":
            np.savez_compressed(out / f"{c['id']}-{int(h)}.npz", trace=x.astype("f"))
        r = measure(c, label, h, m, x, cmd)
        y = np.linalg.norm(x[:, 2:4], axis=1) * 1000
        first = np.flatnonzero(y > 30)
        return dict(
            raw=raw,
            enhanced=enhanced,
            mask=mask,
            hold=hold,
            from_ms=t if mask else None,
            first30=int(first[0] + 1) if len(first) else None,
            peak_after=y[t:].max() if len(y) > t else None,
            **r,
        )

    branches = [job for job in branches if (job[0]["id"] not in ("stick", "straight")) == sport]
    unique = list({(j[0]["id"], *j[1:]): j for j in branches}.values())
    with ThreadPoolExecutor(9) as ex:
        rows = list(ex.map(one, unique))
    write(out / "ablation.tsv", rows)
    print(len(rows))


if __name__ == "__main__":
    investigate(Path(sys.argv[1]), "--sport" in sys.argv)
