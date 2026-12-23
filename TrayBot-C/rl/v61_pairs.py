"""只在相同编号、双方都通过的场次上比较外环，保留所有通过变化。"""

from pathlib import Path
import sys
from statistics import mean
from e6 import read, write, check, public
from e6_run import standard
from v6_eval import models


def pairs(z):
    out = []
    changes = []
    route = []
    roads = {c["id"] for c in public() if standard(c)}
    check(len(roads) == 16, "标准混合路")
    for suite in ("public", "blind", "half"):
        rows = read(z / "eval" / suite / "full.tsv")
        arms = {a: {r["id"]: r for r in rows if r["arm"] == a} for a, _, _ in models(z / "eval/freeze")}
        if suite != "blind":
            for a, scores in arms.items():
                matched = [scores[i] for i in sorted(roads)]
                route.append(
                    dict(
                        suite=suite,
                        arm=a,
                        passed=sum(r["passed"] == "True" for r in matched),
                        finished=sum(r["end"] == "time" for r in matched),
                        **{
                            k: mean(float(r[k]) for r in matched)
                            for k in (
                                "ball_rms_mm",
                                "ball_peak_mm",
                                "speed_mae",
                                "stop_mae",
                                "idle_pitch",
                                "stop_pitch",
                            )
                        },
                    )
                )
        for tier in ("regular", "challenge", "boundary"):
            ids = [i for i in arms["mpc21"] if i.startswith(tier + "/")]
            for hz in (50, 100):
                a = f"rl{hz}"
                for base in ["mpc21", f"pd{hz}", f"episode{hz}"]:
                    first, second = [
                        {i for i in ids if arms[name][i]["passed"] == "True"} for name in (base, a)
                    ]
                    shared = first & second
                    key = dict(suite=suite, tier=tier, arm=a, baseline=base)
                    for i in sorted(first ^ second):
                        loser = base if i in second else a
                        changes.append(
                            dict(
                                **key,
                                id=i,
                                rescued=i in second,
                                issues=arms[loser][i]["issues"],
                                end=arms[loser][i]["end"],
                            )
                        )
                    item = dict(
                        **key,
                        n=len(ids),
                        passed=len(second),
                        common=len(shared),
                        rescued=len(second - first),
                        lost=len(first - second),
                    )
                    for name in (base, a):
                        for k in (
                            "ball_rms_mm",
                            "ball_peak_mm",
                            "speed_mae",
                            "yaw_mae",
                            "stop_mae",
                            "positive_J",
                            "negative_J",
                        ):
                            item[("base_" if name == base else "") + k] = (
                                mean(float(arms[name][i][k]) for i in sorted(shared)) if shared else None
                            )
                    out.append(item)
    for name, records in [("pairs", out), ("paired-changes", changes), ("route", route)]:
        write(z / "report" / (name + ".tsv"), records)
        print(name, len(records))


if __name__ == "__main__":
    pairs(Path(sys.argv[1]))
