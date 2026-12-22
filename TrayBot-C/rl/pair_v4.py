"""固定第 100 次模型后，另抽取 96 场开发对照。不得用于反选检查点。"""

import argparse
import json
from pathlib import Path
import numpy as np
from bc_data import check_split, plan
from e0 import new_run_target
from eval_v4 import write
from v4 import baseline, load, roll


def run(folder, out):
    cases = plan("valuecheck", 14)[240:]
    assert len(cases) == 96
    check_split(cases + plan("valuecheck", 10) + plan("value", 32) + plan("ppo", 200))
    out.mkdir(parents=True)
    (out / "extra.jsonl").write_text("".join(json.dumps(i, sort_keys=True) + "\n" for i in cases))
    models = {"dagger": baseline(), **{s: load(folder / s / "ppo-0100.npz") for s in ("free", "anchor")}}
    scores = []
    for half in (False, True):
        for start in range(0, len(cases), 24):
            part = [dict(c, spec=dict(c["spec"], half=half)) for c in cases[start : start + 24]]
            for model, w in models.items():
                b = roll(part, w, np.random.default_rng(0), 0, record=True)
                for j, (c, r) in enumerate(zip(part, b.rows, strict=True)):
                    scores.append(
                        dict(
                            model=model,
                            half=half,
                            id=c["id"],
                            kind=c["spec"]["kind"],
                            passed=r["pass"],
                            end=r["end"],
                            first=r.get("first_violation", "ok"),
                            covered=r["road"]["covered"],
                            off_map=r["road"]["off_map"],
                            entry_mps=r["road"]["entry_mps"],
                            positive_J=sum(r["cost"]["positive_J"]),
                            **{
                                k: r[k]
                                for k in (
                                    "duration_s",
                                    "ball_rms_mm",
                                    "ball_peak_mm",
                                    "speed_mae",
                                    "yaw_mae",
                                    "stop_mae",
                                    "max_tilt_deg",
                                )
                            },
                        )
                    )
                    if not r["pass"]:
                        stop = round(r["duration_s"] * 1000)
                        a = round(r["first_violation_s"] * 1000)
                        x, z = max(0, a - 1000), min(stop, a + 250)
                        np.savez_compressed(
                            out / f"{model}-{half}-{c['spec']['seed']}.npz",
                            start_ms=x,
                            trace=b.trace[j, x:z],
                            data=b.data[j, x // 5 : (z + 4) // 5],
                        )
                del b
    write(out, "extra", scores)
    print(len(scores), "paired trials")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    run(a.run, a.out)
