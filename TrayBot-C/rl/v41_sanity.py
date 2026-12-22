"""冻结后先比较恒定轮矩偏置和探索的影响。只用已有 E4-B 训练池的常规开发对照。"""

from pathlib import Path
import sys, json
import numpy as np
from e6 import check, write
from pool_b import course
from reward_b import rewards
from v4 import ROOT, native, load, Batch, roll

SIGMA = (0.02, 0.02, 0.005, 0.005)


def probe(folder, paths):
    folder.mkdir()
    cases = course("btrain", 1)[0][0]
    specs = json.dumps([i["spec"] for i in cases])
    rows = []
    for i, path in enumerate(paths):
        w = load(path)
        for mode, delta in [("base", 0.0), ("minus", -0.09), ("plus", 0.09), ("noise", 0.0)]:
            if mode == "noise":
                b = roll(cases, w, np.random.default_rng(89000000 + i), SIGMA, jobs=20)
            else:
                raw, x, t = native.reward_probe(str(ROOT), specs, w, 20, False, delta)
                b = Batch(json.loads(raw), x, t)
            reward = rewards(b)
            for j, r in enumerate(b.rows):
                check(r["valid"] and r["end"] != "numeric", "无效局")
                rows.append(
                    dict(
                        seed=i,
                        mode=mode,
                        case=cases[j]["id"],
                        end=r["end"],
                        reward=float(reward[j].sum()),
                        passed=r["pass"],
                        peak=r["ball_peak_mm"],
                        stop=r["stop_mae"],
                        speed=r["speed_mae"],
                    )
                )
    write(folder / "probe.tsv", rows)
    for i in range(len(paths)):
        for mode in ("base", "minus", "plus", "noise"):
            group = [r for r in rows if r["seed"] == i and r["mode"] == mode]
            print(
                i,
                mode,
                np.mean([r["reward"] for r in group]),
                sum(r["end"] == "time" for r in group),
                sum(r["passed"] for r in group),
            )


if __name__ == "__main__":
    probe(Path(sys.argv[1]), [Path(p) for p in sys.argv[2:]])
