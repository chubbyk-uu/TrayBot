"""开发集对照。分别测整局探索结束时与开放全网更新后的同种子成绩。"""

from pathlib import Path
import sys
import numpy as np
from e6 import read, write, check, FIELDS
from v6 import batches, run
from v6_pool import cases
from v6_train import SEEDS


def compare(z, out):
    out.mkdir()
    final = {
        (r["arm"], int(r["seed"]), r["id"]): r for r in read(z / "freeze/dev.tsv") if r["half"] == "False"
    }
    rows = []
    for hz in (50, 100):
        for seed in SEEDS:
            model = np.load(z / f"episode/{hz}-{seed}/episode-16.npy")
            check(not model[-262:-2].any(), "非零输出层")
            np.save(out / f"episode{hz}-{seed}-16.npy", model)
            group = []
            for part in batches(cases(102000000, 48)):
                b = run(part, hz, model)
                for r in b.rows:
                    end = final[f"episode{hz}", seed, r["id"]]
                    group.append(
                        dict(
                            hz=hz,
                            seed=seed,
                            **{k: r[k] for k in FIELDS},
                            after_pass=end["pass"],
                            after_end=end["end"],
                            after_ball=end["ball_rms_mm"],
                            after_speed=end["speed_mae"],
                            after_duration=end["duration_s"],
                        )
                    )
            done = [r for r in group if r["end"] == r["after_end"] == "time"]
            print(
                hz,
                seed,
                sum(r["pass"] for r in group),
                sum(r["after_pass"] == "True" for r in group),
                len(done),
                *[
                    round(np.mean([float(r[k]) for r in done]), 5)
                    for k in ("ball_rms_mm", "after_ball", "speed_mae", "after_speed")
                ],
            )
            rows.extend(group)
    write(out / "credit.tsv", rows)


if __name__ == "__main__":
    compare(Path(sys.argv[1]), Path(sys.argv[2]))
