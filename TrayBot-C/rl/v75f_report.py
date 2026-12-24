"""Report both sides of each trade, even when the aggregate pass count improves."""

import sys
from pathlib import Path

import numpy as np
from e6 import check, read, write
from v75f_eval import ARCHIVE


def summarize(out):
    overview, changes = [], []
    for suite in ("dev", "near", "new"):
        if suite == "new":
            data = [read(out / "paired" / f"{arm}.tsv") for arm in "DEF"]
        else:
            data = [read(ARCHIVE / "f0" / f"{suite}-{arm}.tsv") for arm in "DE"]
            data.append(read(ARCHIVE / "f3" / f"{suite}.tsv"))
        for half in ("False", "True"):
            pairs = [t for t in zip(*data, strict=True) if t[0]["half"] == half]
            check(
                len(pairs) == {"dev": 48, "near": 72, "new": 96}[suite], "missing rows"
            )
            for trio in pairs:
                check(
                    len({(r["id"], r["half"], r["shift"], r["target"]) for r in trio})
                    == 1,
                    "unpaired",
                )
                if len({(r["passed"], r["end"]) for r in trio}) > 1:
                    changes.append(
                        {
                            "suite": suite,
                            "half": half,
                            "id": trio[0]["id"],
                            "shift": trio[0]["shift"],
                            **{
                                arm: r["issues"] or "pass"
                                for arm, r in zip("DEF", trio, strict=True)
                            },
                        }
                    )
            passed = np.array([[r["passed"] == "True" for r in t] for t in pairs])
            finish = np.array([[r["end"] == "time" for r in t] for t in pairs])
            common = passed.all(axis=1)
            for j, arm in enumerate("DEF"):
                overview.append(
                    {
                        "suite": suite,
                        "half": half,
                        "arm": arm,
                        "count": len(pairs),
                        "passed": passed[:, j].sum(),
                        "finished": finish[:, j].sum(),
                        "gains_F": (passed[:, 2] & ~passed[:, j]).sum(),
                        "losses_F": (~passed[:, 2] & passed[:, j]).sum(),
                        "more_finishes_F": (finish[:, 2] & ~finish[:, j]).sum(),
                        "new_early_F": (~finish[:, 2] & finish[:, j]).sum(),
                        "common": common.sum(),
                        **{
                            key: np.mean(
                                [
                                    float(t[j][key])
                                    for t, ok in zip(pairs, common, strict=True)
                                    if ok
                                ]
                            )
                            if common.any()
                            else None
                            for key in ["rms", "peak", "speed", "yaw", "stop"]
                        },
                    }
                )
    write(out / "matched.tsv", overview)
    write(out / "changes.tsv", changes)


if __name__ == "__main__":
    summarize(Path(sys.argv[1]))
