"""按事先约定取中位种子。开发选择与道路验收分开。"""

from pathlib import Path
import json
import sys
import shutil
import time
import numpy as np
from v6 import run, batches
from e6 import write, read, check, digest, FIELDS
from v6_train import SEEDS, BUDGET, MODES
from e6_report import window


def ready(path):
    # Producers publish the summary only after closing all checkpoint files.
    start = time.monotonic()
    while not path.exists():
        check(time.monotonic() - start < 1200, "没有对应训练结果 " + str(path))
        time.sleep(3)


def evaluate(root, out):
    out.mkdir()
    plan = list(map(json.loads, (root / "dev.jsonl").read_text().splitlines()))
    summary, rows, updates = [], [], []
    episodic = []
    for seed in SEEDS:
        for hz in (50, 100):
            d = root / f"{hz}-{seed}"
            ready(d / "updates.tsv")
            updates.extend(read(d / "updates.tsv"))
            for name in ("bc", *MODES, "episode"):
                file = d / ("bc.npy" if name == "bc" else f"{name}-{BUDGET}.npy")
                if name == "episode":
                    e = root.parent / "episode" / d.name
                    ready(e / "episode.tsv")
                    episodic.extend(read(e / "episode.tsv"))
                    file = e / file.name
                arm = f"{name}{hz}"
                model = np.load(file)
                shutil.copyfile(file, out / f"{arm}-{seed}.npy")
                for half in (False, True):
                    key = dict(arm=arm, seed=seed, half=half)
                    part = []
                    for group in batches(plan):
                        b = run(
                            [dict(c, spec=dict(c["spec"], half=half)) for c in group],
                            hz,
                            model,
                            record=True,
                        )
                        for i, r in enumerate(b.rows):
                            x = b.frames(i)
                            s = window(r, x, 1 + half)
                            part.append(
                                dict(
                                    **key,
                                    **{k: r[k] for k in FIELDS},
                                    stop_pitch=s["stop_pitch"],
                                    stop_roll=s["stop_roll"],
                                )
                            )
                            if r["end"] != "time":
                                np.savez_compressed(
                                    d / f"dev-{name}-{int(half)}-{r['id'].split('/')[-1]}.npz",
                                    trace=x[-1000:, :39],
                                )
                    rows.extend(part)
                    done = [r for r in part if r["end"] == "time"]
                    summary.append(
                        dict(
                            **key,
                            passed=sum(r["pass"] for r in part),
                            finished=len(done),
                            ball=np.mean([r["ball_rms_mm"] for r in done]) if done else None,
                            speed=np.mean([r["speed_mae"] for r in done]) if done else None,
                        )
                    )
    write(out / "episode.tsv", episodic)
    write(out / "updates.tsv", updates)
    write(out / "dev.tsv", rows, [k for k in rows[0] if k != "half"] + ["half"])
    write(out / "summary.tsv", summary)
    selected = []
    for arm in sorted(set(r["arm"] for r in summary)):
        rank = sorted(
            [r for r in summary if r["arm"] == arm and not r["half"]],
            key=lambda r: (r["passed"], r["seed"]),
        )
        check(len(rank) == 3, arm)
        r = rank[1]
        file = out / f"{arm}-{r['seed']}.npy"
        selected.append(dict(arm=arm, file=file.name, sha256=digest(file)))
        print(arm, [(t["passed"], t["finished"]) for t in rank], r["seed"])
    write(out / "frozen.tsv", selected)


if __name__ == "__main__":
    evaluate(Path(sys.argv[1]), Path(sys.argv[2]))
