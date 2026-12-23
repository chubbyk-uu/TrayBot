"""固定同一条驾驶实录，核对六个模型的路径离散程度。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import numpy as np
from manual import run as drive, measure
from v41_idle import stick
from v61_train import SEEDS
from e6 import check, write, read


def pad(z):
    out = z / "pad"
    out.mkdir()
    cmd = stick()
    c = dict(id="pad", arena=True, sport=False, seed=0)
    selected = {r["file"] for r in read(z / "freeze/frozen.tsv")}
    prior = {(r["arm"], r["half"]): r for r in read(z / "eval/manual/drive.tsv") if r["case"] == "pad"}

    def one(job):
        hz, seed, h = job
        a = f"rl{hz}"
        name = f"{a}-{seed}.npy"
        policy = (f"v61-{hz}", np.load(z / "freeze" / name))
        m, x, _ = drive(c, policy, h, cmd, enhanced=True)
        r = measure(c, a, h, m, x, cmd)
        valid = name in selected
        if valid:
            base = prior[a, str(h)]
            for k in r:
                check(("" if r[k] is None else str(r[k])) == base[k], (k, a, h))
        i = np.arange(0, len(x), 100)
        i = np.unique(np.r_[i, len(x) - 1])
        np.savez_compressed(
            out / f"{a}-{seed}-{int(h)}.npz",
            ms=i.astype("i") + 1,
            xy=x[i, 10:12].astype("f"),
            motion=x[i, 6:10].astype("f"),
            ball=x[i, 2:4].astype("f"),
        )
        return dict(
            seed=seed,
            selected=valid,
            **r,
            peak_s=(np.linalg.norm(x[:, 2:4], axis=1).argmax() + 1) / 1000,
            last2_peak_mm=np.linalg.norm(x[-2000:, 2:4], axis=1).max() * 1000,
            end_x=x[-1, 10],
            end_y=x[-1, 11],
        )

    with ThreadPoolExecutor(12) as ex:
        rows = list(ex.map(one, [(hz, s, h) for hz in [50, 100] for s in SEEDS for h in [False, True]]))
    write(out / "pad.tsv", rows)
    print("飞智复核", len(rows), "完赛", sum(r["end"] == "time" for r in rows))


if __name__ == "__main__":
    pad(Path(sys.argv[1]))
