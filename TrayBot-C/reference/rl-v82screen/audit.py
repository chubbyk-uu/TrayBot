"""复核上坡停车的三种结局、静态增益和训练日志中的停稳含义。只读已归档的数据。"""

import csv
import gzip
import json
from pathlib import Path

import numpy as np
from v8_archive import read
from v8_rest import gains

root = Path(__file__).resolve().parent
trained = root.parent / "rl-v82r" / "sac"
screen = root / "screen"


def training():
    with gzip.open(trained / "course.jsonl.gz", "rt") as f:
        specs = {
            str(c["seed"]): c
            for bank in map(json.loads, f)
            if bank["level"] == 1
            for c in bank["specs"]
            if c["task"] == "slope_stop"
        }
    with gzip.open(trained / "episodes.tsv.gz", "rt") as f:
        ended = [r for r in csv.DictReader(f, delimiter="\t") if r["seed"] in specs and r["end"] == "time"]
    for direction in ("uphill", "downhill"):
        rows = [r for r in ended if r["kind"] == direction and float(specs[r["seed"]]["grade"]) >= 12]
        # mm16 只在第 800 拍已锁存时写入。数值为零时同样计入。
        print(
            direction,
            ">=12 deg",
            len(rows),
            "any",
            sum(int(r["parking_16_40"]) for r in rows),
            "locked16",
            sum(r["mm16"] != "" for r in rows),
        )


def uphill():
    rows = [r for r in read(screen / "slope.tsv.gz") if r["kind"] == "uphill"]
    cases = sorted({(r["height"], r["mode"]) for r in rows})
    states = [{"id": "park/" + h + "-" + m} for h, m in cases]
    slopes = {}
    for step, weight in zip(
        read(screen / "summary.tsv.gz"), np.load(screen / "models.npz")["ema"], strict=True
    ):
        _, k = gains(weight, states)
        slopes[step["batch"]] = dict(zip(cases, k, strict=True))
    groups = {
        "tilt": [r for r in rows if r["end"] == "tilt"],
        "locked": [r for r in rows if r["locked_final"] == "1"],
        "unlocked": [r for r in rows if r["locked_final"] == "0"],
    }
    assert sum(map(len, groups.values())) == len(rows)
    for tag, group in groups.items():
        local = [slopes[r["batch"]][r["height"], r["mode"]] for r in group]
        print(
            tag,
            len(group),
            "positive gain",
            sum(x > 0 for x in local),
            "alarm",
            sum(r["alarm25"] == "True" for r in group),
            "saturated",
            sum(int(r["sat_after"]) > 0 for r in group),
            "latched",
            sum(bool(r["lock_s"]) for r in group),
        )
        if tag != "tilt":
            mm = np.array([float(r["distance_mm"]) for r in group])
            print(
                "median mm",
                np.median(mm),
                ">500 mm",
                sum(mm > 500),
                "median speed",
                np.median([float(r["late_speed"]) for r in group]),
                "max parking reward",
                max(float(r["late_park_reward"]) for r in group),
            )


if __name__ == "__main__":
    training()
    uphill()
