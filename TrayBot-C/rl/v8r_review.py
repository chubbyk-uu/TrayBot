"""在原版与修正版 SAC 的相同步数快照上，复核熵差、坡道表现和动作方向。"""

import argparse
import json
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
from v8_archive import read, save, seal, sha
from v8_compare import slopes
from v8_grade import panel


def entropy(rows):
    # 老版只存了 g < 0.01 和 g > 0.99 两组的均值。两组均用端点近似其目标熵。
    subset = rows[-300:]
    bounds = torch.from_numpy(np.stack([sac.bounds(int(r["batch"])) for r in subset]))
    targets = torch.stack([sac.entropy_target(torch.tensor([0.0, 1.0]), b) for b in bounds]).numpy()
    result = {}
    for i, k in enumerate(("quiet", "drive")):
        h = np.array([float(r["entropy_" + k]) for r in subset])
        result["delta_" + k] = float((h - targets[:, i]).mean())
    for key in (
        "alpha",
        "alpha_quiet",
        "alpha_drive",
        "q_grad",
        "actor_grad",
        "q_clip",
        "actor_clip",
        "td",
        "q_gap",
        "trace1",
        "trace2",
        "sat",
    ):
        if key in subset[0]:
            result[key] = float(np.mean([float(r[key]) for r in subset]))
    result["q_abs_max"] = max(float(r["q_abs_max"]) for r in rows if r.get("q_abs_max"))
    result["failures"] = sum(int(r["failures"]) for r in subset)
    return result


def directions(rows):
    for policy in ("raw", "ema"):
        for deg in ("6", "12", "20"):
            cases = [r for r in rows if r["policy"] == policy and r["degree"] == deg]
            assert len(cases) == 40
            valid = [r for r in cases if r["valid"] == "1"]

            def same(group, k):
                return sum(float(r[k]) * float(r["r400"]) > 0 for r in group)

            row = {
                "policy": policy,
                "grade": deg,
                "valid": len(valid),
                "failures": sum(int(r["failed"]) for r in valid),
                "agree": same(valid, "q"),
                "one": same(valid, "boot1"),
                "mix": same(valid, "mix"),
            }
            for field in ("q", "r16", "r64", "r400", "std"):
                row["mean_" + field] = np.mean([float(r[field]) for r in valid]) if valid else ""
            if policy == "raw":
                strong = [r for r in valid if abs(float(r["r400"])) > 2 * float(r["se"])]
                row.update(strong=len(strong), agree_strong=same(strong, "q"))
            yield row


def review(old, new, probes, out):
    out.mkdir()
    details, stats, summary, angles, roads = [], [], [], [], {}
    for name, src in (("old", old), ("new", new)):
        info = json.loads((src / "run.json").read_text())
        budget = int(info["batch"])
        assert sha(src / "ema.npy") == json.loads((src / f"stage-{budget}.json").read_text())["ema_sha256"]
        assert info["course_sha256"] == json.loads((old / "run.json").read_text())["course_sha256"]
        assert info["init_sha256"] == json.loads((old / "run.json").read_text())["init_sha256"]
        stats.append(dict(model=name, batch=budget, **entropy(read(src / "updates.tsv.gz"))))
        readings = read(probes / (name + ".tsv"))
        save(out / (name + ".tsv.gz"), readings)
        angles.extend(dict(model=name, **r) for r in directions(readings))
        weight = np.load(src / "ema.npy")
        # 固定的十构型、水平与随动、通过与坡停，保留所有失败局和各窗口有效条数。
        path = out / (name + "-grades.tsv.gz")
        save(path, list(panel(weight, False)))
        summary.extend(dict(model=name, **r) for r in slopes(read(path)))
        roads[name] = {r["id"]: r for r in read(src / "road.tsv.gz") if int(r["batch"]) == budget}
        print(name, budget, stats[-1], flush=True)
    assert len(roads["old"]) == 48 and roads["old"].keys() == roads["new"].keys()
    for identity, x in roads["old"].items():
        y = roads["new"][identity]
        delta = int(y["passed"] == "True") - int(x["passed"] == "True")
        record = {"id": identity, "delta": delta}
        for label, row in [("old", x), ("new", y)]:
            record.update(
                {
                    label + "_" + k: row[k]
                    for k in ("passed", "end", "issues", "seconds", "speed", "yaw", "stop")
                }
            )
        details.append(record)
    save(out / "roads.tsv.gz", details)
    save(out / "stats.tsv.gz", stats)
    save(out / "direction.tsv.gz", angles)
    save(out / "grades.tsv.gz", summary)
    seal(out)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for k in ("old", "new", "probes", "out"):
        p.add_argument(k, type=Path)
    args = p.parse_args()
    review(args.old, args.new, args.probes, args.out)
