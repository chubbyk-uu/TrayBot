"""模型列表与种子清单先落盘。封存后一次运行，新驾驶指令和新道路分开记分。"""

from pathlib import Path
import sys
import json
from e6 import REF, read, write, check, digest
from manual import fingerprint, frozen
from manual_check import sticks
from v4 import load, baseline
from v41 import roads
from v41_eval import driving, road_table


def unseen(out, paths):
    out.mkdir()
    arms = {f"m{i}": load(p) for i, p in enumerate(paths)}
    arms["dagger"] = baseline()
    write(out / "models.tsv", [dict(arm=f"m{i}", sha256=digest(p)) for i, p in enumerate(paths)])
    taken = {c["sha256"] for c in frozen()}
    taken.update(r["sha256"] for r in read(REF / "manual-1/unseen/plan.tsv"))
    for folder in ("match", "second", "third"):
        for file in (REF / "rl-v41" / folder).glob("samples-*.tsv"):
            taken.update(
                r["source"].split("/")[-1]
                for r in read(file)
                if r["group"] in ("sport", "stop", "drive")
            )
    plan = []
    for i in range(48):
        c = dict(id=f"curve-{i:02}", seed=88000000 + i, sport=i % 2 == 1, arena=False, seconds=36)
        key = fingerprint(sticks(c))
        check(key not in taken, "指令重复")
        taken.add(key)
        plan.append(dict(**c, sha256=key))
    write(out / "plan.tsv", plan)
    cases = roads(88100000)
    (out / "roads.jsonl").write_text("".join(json.dumps(c, sort_keys=True) + "\n" for c in cases))
    driving(out, arms, [False], plan, sticks)
    road_table(out, arms, [False], cases)


if __name__ == "__main__":
    unseen(Path(sys.argv[1]), [Path(f) for f in sys.argv[2:]])
