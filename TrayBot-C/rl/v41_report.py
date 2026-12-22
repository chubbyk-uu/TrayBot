"""开发或新样本的配对统计。保留失败，跟踪同时报告全组和共同完赛。"""

from pathlib import Path
import sys
import numpy as np
from e6 import check, read, write


def report(folder):
    results = []
    for group, name in [("road", "roads"), ("standard", "drive"), ("sport", "drive")]:
        data = read(folder / (name + ".tsv"))
        if group != "road":
            data = [i for i in data if (i["sport"] == "True") == (group == "sport")]
        for h in dict.fromkeys(r["half"] for r in data):
            part = [r for r in data if r["half"] == h]

            def index(a, part=part):
                rows = [r for r in part if r["arm"] == a]
                check(len(rows) == len({r["case"] for r in rows}), a)
                return {r["case"]: r for r in rows}

            base = index("dagger")
            for a in dict.fromkeys(r["arm"] for r in part):
                rows = index(a)
                check(rows.keys() == base.keys(), a)
                ok = {k for k in rows if rows[k]["passed"] == "True"}
                old = {k for k in base if base[k]["passed"] == "True"}
                common = [k for k in rows if rows[k]["end"] == base[k]["end"] == "time"]
                stats = dict(
                    group=group,
                    half=h,
                    arm=a,
                    n=len(rows),
                    passed=len(ok),
                    complete=sum(i["end"] == "time" for i in rows.values()),
                    saved=len(ok - old),
                    lost=len(old - ok),
                    common=len(common),
                    peak=max(float(i["peak"]) for i in rows.values()),
                )
                for key in ("speed", "yaw", "ball"):
                    stats[key] = (
                        np.mean([float(i[key]) for i in rows.values()])
                        if all(i[key] for i in rows.values())
                        else None
                    )
                    stats["paired_delta_" + key] = (
                        np.mean([float(rows[k][key]) - float(base[k][key]) for k in common])
                        if common
                        else None
                    )
                stats["idle_mm"] = 1000 * float(rows["idle-0"]["net"]) if "idle-0" in rows else None
                stats["idle_max_mm"] = (
                    1000 * float(rows["idle-0"]["travel"]) if "idle-0" in rows else None
                )
                for col in ("rest_low", "rest_hf"):
                    vals = [float(i[col]) for i in rows.values() if i.get(col)]
                    stats[col] = max(vals, default=None)
                stats["n"] = stats.pop("n")  # Keep a populated field after optional measurements.
                results.append(stats)
    write(folder / "summary.tsv", results)


if __name__ == "__main__":
    report(Path(sys.argv[1]))
