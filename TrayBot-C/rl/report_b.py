"""从成对的逐场记录汇总 E4-B。按实际的模型和工况编号配对，保留每次得失。"""

import argparse
import csv
from pathlib import Path
from statistics import mean

from bc_eval import table
from e0 import new_run_target

METRICS = ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae", "positive_J", "entry_mps")


def read(folder, key):
    with (folder / (key + ".tsv")).open() as f:
        return list(csv.DictReader(f, delimiter="\t"))


def means(items, keys):
    return {k: mean(float(r[k]) for r in items) if items else "NA" for k in keys}


def summarize(source, out, steps):
    out.mkdir(parents=True)
    summaries, changes, signals = [], [], []
    ref = {}
    for step in steps:
        folder = source / f"test-{step}"
        scores = read(folder, "scores")
        traces = read(folder, "torque")
        jitter = read(folder, "jitter")
        spectrum = {r["model"]: r for r in read(folder, "nyquist")}
        for h in ("False", "True"):
            models = {
                m: {i["id"]: i for i in scores if i["half"] == h and i["model"] == m}
                for m in ("dagger", "weak", "medium")
            }
            base = models["dagger"]
            if len(scores) != 288 or len(base) != 48 or base != ref.setdefault(h, base):
                raise ValueError("缺少场次或冻结成绩不一致")
            for model, runs in models.items():
                if runs.keys() != base.keys():
                    raise ValueError("场次不匹配")
                if model == "dagger" and step != steps[0]:
                    continue
                tag = dict(model=model, step=step if model != "dagger" else 0, half=h)

                def match(r, model=model, h=h):
                    return r["model"] == model and r["half"] == h

                indices = [r for r in read(folder, "summary") if match(r)]
                if len(indices) != 1:
                    raise ValueError("模型标签重复")
                meta = indices[0]
                for name, row in runs.items():
                    if row["passed"] != base[name]["passed"]:
                        changes.append(
                            dict(
                                **tag,
                                id=name,
                                passed=row["passed"],
                                first=row["first"],
                                old_mae=base[name]["speed_mae"],
                                new_mae=row["speed_mae"],
                            )
                        )
                q = spectrum[model]
                quiet = [i for i in jitter if match(i) and i["phase"] in ("stand", "idle", "stop")]
                for group, field, value in (("completed", "end", "time"), ("passed", "passed", "True")):
                    ids = [k for k in runs if runs[k][field] == base[k][field] == value]
                    info = dict(
                        **tag,
                        group=group,
                        n=len(ids),
                        **{
                            k: meta[k]
                            for k in (
                                "passed",
                                "complete",
                                "won",
                                "lost",
                                "stand",
                                "flat",
                                "covered",
                                "stand_mm",
                                "stop_mm",
                                "impact_mm",
                                "recovery_mm",
                            )
                        },
                        rho100=q["rho100"],
                        max_rho=q["max_rho"],
                        quiet_windows=len(quiet),
                    )
                    for key in ("roll_hf100", "diff_hf100", "pitch_hf100", "common_hf100"):
                        info[key] = max((float(r[key]) for r in quiet), default="NA")
                    new = means([runs[k] for k in ids], METRICS)
                    old = means([base[k] for k in ids], METRICS)
                    summaries.append(
                        dict(
                            **info, **new, **{"delta_" + k: new[k] - old[k] if ids else "NA" for k in METRICS}
                        )
                    )
                for phase in ("stand", "idle", "stop", "impact", "recovery", "cruise"):
                    t = [r for r in traces if match(r) and r["phase"] == phase]
                    signals.append(
                        dict(
                            **tag,
                            phase=phase,
                            n=len(t),
                            **means(t, [k for k in traces[0] if k.startswith(("same_state_", "sent_"))]),
                        )
                    )
    table(out / "overview.tsv", summaries)
    table(out / "phases.tsv", signals)
    if changes:
        table(out / "changes.tsv", changes)
    print(len(summaries), "comparisons", len(changes), "changes")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--source", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--through", type=int, choices=(100, 200, 300, 400), default=400)
    a = ap.parse_args()
    if not new_run_target(a.out):
        ap.error("需要 run/ 下的新目录")
    summarize(a.source, a.out, list(range(100, a.through + 1, 100)))
