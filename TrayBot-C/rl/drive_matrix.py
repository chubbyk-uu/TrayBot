"""按操纵类型、地形、档位核对训练和开发。不能用运动指令代替实际接触计数。"""

import argparse
from collections import defaultdict
from pathlib import Path

from drive_motion import MOVES, training_bank
from drive_run import cases
from v8_archive import read, save


def family(s):
    group = s["group"]
    task = s.get("task", "")
    if group.startswith("record"):
        return "record-only"
    if group == "motion":
        return f"{s['lane']}/{task}"
    if group == "roll":
        return f"{s['kind']}/{task}"
    if group == "edge":
        return f"lane{s['spawn']}/" + (task or s["id"].split("-")[-1])
    if group in ("hillpark", "straight", "response"):
        if group == "hillpark":
            return "slope/"+s["id"].split("-")[-1]
        return "slope/straight" if group == "straight" else "flat/spin"
    if group == "flat":
        if task in MOVES or task == "spin":
            return "flat/"+task
        if not task or task in ("turn", "slalom"):
            return "flat/turn"
    if group == "stress" and s.get("spawn"):
        return f"stress/lane{s['spawn']}"
    if group in ("cross", "slope"):
        return group+"/"+(task or s["id"].split("-")[-1])
    if group == "traverse":
        return "center/traverse"
    if group == "park" and s.get("spawn") == 1:
        return "slope/stop"
    return f"{group}/{task}"


def matrix(metrics):
    test = defaultdict(list)
    train = defaultdict(list)
    for s in cases():
        test[family(s), int(s["sport"])].append(s["id"])
    for b in range(11):
        for s in training_bank(b, fixed=False):
            r = metrics[s["seed"]]
            assert s["task"] == r["task"] and s["group"] == r["group"]
            train[family(s), int(s["sport"])].append(r)
    for g, sport in sorted(test.keys() | train.keys()):
        a, b = train[g, sport], test[g, sport]
        if not a and g != "record-only":
            raise ValueError((g,sport))
        yield dict(family=g, sport=sport, train=len(a), dev=len(b), time=sum(r["end"]=="time" for r in a),
                   touched=sum(int(r["contact"])>0 for r in a),
                   active_touch=sum(int(r["on_active"])>0 for r in a),
                   flip_touch=sum(int(r["on_reverse"])>0 for r in a),
                   flip_near_200ms=sum(int(r["near_contact"])>0 for r in a),
                   flip_near_land=sum(int(r["near_land"])>0 for r in a),
                   train_seeds=",".join(r["seed"] for r in a), dev_ids=",".join(b) or "-")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    root = parser.parse_args().out
    source = read(root/"intent.tsv.gz")
    save(root/"matrix.tsv", list(matrix({int(a["seed"]):a for a in source if a["seed"]})))
