"""从训练记录核对应有的决策数、配对清单与实际仿真时长。"""

import sys
import json
from collections import defaultdict
from pathlib import Path
import numpy as np
from e6 import check, read, write
from v6_train import SEEDS, BUDGET
from v6_pool import cases


def costs(z, folder):
    lines = []
    for hz in (50, 100):
        for seed in SEEDS:
            d = z / folder / f"{hz}-{seed}"
            logs = read(d / ("updates.tsv" if folder == "data" else "episode.tsv"))
            groups = defaultdict(list)
            plan = cases(seed, BUDGET * 12)
            for rec in map(json.loads, (d / "rows.jsonl").read_text().splitlines()):
                j = rec["batch"] - 1
                expected = [c["id"] for c in plan[j * 12 : j * 12 + 12]]
                if folder == "episode" and j < 16:
                    expected = np.repeat(expected, 2).tolist()
                check([r["id"] for r in rec["rows"]] == expected, d)
                groups[rec.get("mode", "episode")].extend(rec["rows"])
            for arm, rows in groups.items():
                updates = [u for u in logs if u.get("mode", "episode") == arm]
                steps = sum(r["decisions"] for r in rows)
                check(len(updates) == 32 and steps == sum(int(u["steps"]) for u in updates), arm)
                lines.append(
                    dict(
                        hz=hz,
                        seed=seed,
                        arm=arm,
                        steps=steps,
                        episodes=len(rows),
                        sim_s=sum(r["duration_s"] for r in rows),
                        paired_wall_s=logs[-1]["elapsed"],
                        batches=len(updates),
                        finished=sum(r["end"] == "time" for r in rows),
                        passed=sum(r["pass"] for r in rows),
                        position=updates[-1]["position"],
                        velocity=updates[-1]["velocity"],
                    )
                )
    write(z / (folder + "-cost.tsv"), lines)
    print(
        sum(r["episodes"] for r in lines),
        sum(r["steps"] for r in lines),
        round(sum(r["sim_s"] for r in lines), 2),
    )


if __name__ == "__main__":
    costs(Path(sys.argv[1]), sys.argv[2])
