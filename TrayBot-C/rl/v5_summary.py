"""从逐场表重建成对得失与共同完赛口径，不把三个种子当成独立工况。"""

from pathlib import Path
from collections import Counter
import csv, sys
from statistics import mean
from e6 import check, write


def summarize(src, out):
    with src.open() as f:
        rows = list(csv.DictReader(f, delimiter="\t"))
    rec = {(r["arm"], r["half"], r["id"]): r for r in rows}
    arms = list(dict.fromkeys(r["arm"] for r in rows))
    keys = sorted({r["id"] for r in rows})
    check(len(arms) == 8 and len(keys) == 96 and len(rec) == len(rows) == 1536, "缺少对照")
    metrics = [
        "ball",
        "peak",
        "speed",
        "yaw",
        "stop",
        "tilt",
        "sat",
        "idle_hf",
        "stop_hf",
        "stand_delta",
        "impact_delta",
        "first200",
        "last800",
    ]
    summary = []
    groups = ["all"] + sorted({k.split("/")[0] for k in keys})
    for half in ["False", "True"]:
        for name in groups:
            ids = [k for k in keys if name == "all" or k.startswith(name + "/")]
            for arm in arms:
                a = [rec[arm, half, k] for k in ids]
                b = [rec["mpc21", half, k] for k in ids]
                g = [rec["gate", half, k] for k in ids]
                n = Counter(r["end"] for r in a)

                def wins(ref, alt):
                    return sum(
                        r["passed"] == "True" and t["passed"] == "False"
                        for r, t in zip(ref, alt, strict=True)
                    )

                row = dict(
                    half=half,
                    group=name,
                    arm=arm,
                    n=len(ids),
                    passed=sum(r["passed"] == "True" for r in a),
                    complete=n["time"],
                    tilt_end=n["tilt"],
                    rim=n["rim"],
                    other=len(a) - n["time"] - n["tilt"] - n["rim"],
                    survival=mean(float(r["duration"]) for r in a),
                    rescued=wins(a, b),
                    lost=wins(b, a),
                    vs_gate_win=wins(a, g),
                    vs_gate_loss=wins(g, a),
                    new_end=sum(r["new_end"] == "True" for r in a),
                    fallback=sum(int(r["fallback"]) for r in a),
                    timeout=sum(int(r["timeout"]) for r in a),
                    ticks=sum(int(r["solves"]) for r in a),
                )
                check(row["rescued"] - row["lost"] == sum(int(r["gain"]) for r in a), arm)
                for label, key, val in [("finish", "end", "time"), ("success", "passed", "True")]:
                    common = [r for r in a if all(rec[s, half, r["id"]][key] == val for s in arms)]
                    row[label] = len(common)
                    for m in metrics:
                        vals = [float(r[m]) for r in common if r[m]]
                        row[label + "_" + m] = mean(vals) if vals else None
                summary.append(row)
    write(out, summary)
    for r in summary:
        if r["group"] == "all":
            print(
                *(r[k] for k in ["half", "arm", "passed", "complete", "rescued", "lost", "new_end"]),
                round(r["finish_ball"], 4),
                round(r["finish_stop"], 6),
            )


if __name__ == "__main__":
    summarize(*map(Path, sys.argv[1:]))
