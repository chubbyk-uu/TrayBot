"""复测三颗种子的驻车反馈，与各自原版逐场配对。"""

import sys
from pathlib import Path
from e6 import check, read, write, digest
from v41_eval import driving, road_table
from v41_idle import HOME
from manual import frozen
from v4 import load


def evaluate(out):
    out.mkdir()
    paths = {f"m{i}": HOME / f"start/start-{i}.npz" for i in range(3, 6)}
    models = {label: load(path) for label, path in paths.items()}
    write(out / "models.tsv", [dict(arm=k, sha256=digest(p)) for k, p in paths.items()])
    road_table(out, models, [False, True], policy="student-quiet")
    driving(out, models, [False, True], frozen(), policy="student-quiet")
    for mode in ("drive", "roads"):
        key = lambda r: (r["arm"], r["half"], r["case"])
        original = {key(r): r for r in read(HOME / "final" / (mode + ".tsv")) if r["arm"] in models}
        data = read(out / (mode + ".tsv"))
        check({key(r) for r in data} == original.keys() and len(data) == len(original), mode)
        diffs = [
            dict(
                case=r["case"],
                arm=r["arm"],
                half=r["half"],
                old=original[key(r)]["passed"],
                passed=r["passed"],
                end=r["end"],
            )
            for r in data
            if (r["passed"], r["end"]) != (original[key(r)]["passed"], original[key(r)]["end"])
        ]
        print(mode, len(data), "changed", len(diffs), diffs[:3])


if __name__ == "__main__":
    evaluate(Path(sys.argv[1]))
