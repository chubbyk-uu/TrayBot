"""V6 四维外环。教师只用于保持对照和生成示范。"""

import json
from pathlib import Path
import sys
import numpy as np
from e6 import ROOT, native, check, normalize, load_plan, batch, FIELDS, problems, write
from v5 import Batch, batches, hard


def run(plan, hz, weights=None, noise=None, record=False, jobs=24, stand=False, seconds=16):
    specs = [normalize(c) for c in plan]
    check(len({s.get("half", False) for s in specs}) == 1, "步长不一致")
    mode = "hold" if weights is None else "policy"
    if noise is None:
        noise = np.zeros((len(specs), seconds * hz, 4), "f")
    check(np.isfinite(noise).all(), "无效扰动")
    raw, data, trace = native.outer(
        str(ROOT),
        json.dumps(specs, allow_nan=False),
        hz,
        mode,
        np.empty(0, "f") if weights is None else weights,
        noise,
        jobs,
        record,
        stand,
        seconds,
    )
    rows = json.loads(raw)
    check(np.isfinite(data).all(), "非有限采样")
    for c, r in zip(plan, rows, strict=True):
        check(r["valid"] and r["end"] != "numeric", c)
        r.update(
            id=c["id"], positive_J=sum(r["cost"]["positive_J"]), negative_J=sum(r["cost"]["negative_J"])
        )
        if "road" in r:
            r.update(entry_mps=r["road"]["entry_mps"], issues="|".join(problems(r)))
            check(r["pass"] == (not r["issues"]), c)
    return Batch(rows, data, trace, hz)


def hold(out):
    rows = []
    for half in [False, True]:
        for part in batches(load_plan() + hard()):
            cases = [dict(c, spec=dict(c["spec"], half=half)) for c in part]
            native_rows, traces, _ = batch(cases, "mpc21")
            for hz in (100, 50):
                b = run(cases, hz, record=True)
                for i, (r, original) in enumerate(zip(b.rows, native_rows, strict=True)):
                    f = b.frames(i)
                    if hz == 100:
                        check(
                            np.array_equal(f[:, :22], traces[i, : len(f)])
                            and all(r[k] == original[k] for k in FIELDS),
                            r["id"],
                        )
                    if hz == 50:
                        ms = f[:: 1 + half, 22:27]
                        check(np.array_equal(ms[10 : len(ms) - 10 : 20], ms[20::20]), r["id"])
                    rows.append(
                        dict(
                            half=half,
                            hz=hz,
                            labels=int(b.data[i, :, 114].sum()),
                            **{k: r[k] for k in FIELDS},
                        )
                    )
    write(out, rows)
    for hz in (100, 50):
        a = [r for r in rows if r["hz"] == hz and not r["half"]]
        print(
            hz, sum(r["pass"] for r in a[:48]), sum(r["pass"] for r in a[48:]), sum(r["labels"] for r in a)
        )


if __name__ == "__main__":
    hold(Path(sys.argv[1]))
