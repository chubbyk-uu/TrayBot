"""复核候选与原有两个时间点。候选名单由固定球数据预先确定，复核后不回选。"""

import argparse
import json
from pathlib import Path

import numpy as np
from v8_archive import read, save, seal, sha
from v8_compare import average, finished, ok, profile, slopes
from v8_eval import compare
from v8_rescreen import hills, verify
from v8_select import stop_stats

REFERENCE = Path("reference/rl-v82r/eval")
HOLDS = ("half", "kind", "grade", "seconds", "height", "mode", "deck")


def pairs(base, current, half, group):
    old = profile(base, half, group)
    new = profile(current, half, group)
    assert old.keys() == new.keys() and all(old[k]["seed"] == new[k]["seed"] for k in old)
    common = [k for k in old if ok(new[k]) and ok(old[k])]
    detail = {"half": half, "profile": group, "shared": len(common)}
    for name, a, b in (("gained", new, old), ("lost", old, new)):
        detail[name] = ",".join(k for k in a if ok(a[k]) and not ok(b[k]))
        detail[name + "_finish"] = ",".join(k for k in a if finished(a[k]) and not finished(b[k]))
    for name, rows in (("base", old), ("current", new)):
        for metric in ("speed", "yaw", "stop", "rms", "peak"):
            if metric in ("rms", "peak") and group != "hybrid":
                continue
            detail[name + "_" + metric] = average([rows[k] for k in common], metric)
    return detail


def verify_hills(rows, reference):
    def index(r):
        return tuple(str(r[k]) for k in HOLDS)

    lookup = {index(r): r for r in reference}
    assert len(lookup) == len(reference)
    for row in rows:
        match = lookup.pop(index(row))
        assert all(("" if row[k] is None else str(row[k])) == v for k, v in match.items()), index(row)


def free_parking(rows, half):
    # 原表的 hybrid_drift_mm 只取 830 mm 固定质量车，另列 18 辆车的最差值。
    park = [r for r in rows if r["half"] == half and r["group"] == "park"]
    assert len(park) == len({r["id"] for r in park}) == 18
    worst = max(park, key=lambda r: float(r["net_mm"]))
    return {
        "free_park_complete": sum(finished(r) for r in park),
        "free_worst_id": worst["id"],
        "free_max_mm": worst["net_mm"],
        "free_max_pitch": average(park, "pitch", max),
    }


def review(root, scan, choices, out):
    if (out / "SHA256SUMS").exists():
        raise FileExistsError(out)
    candidates = [int(r["center"]) for r in read(choices)]
    assert candidates and len(set(candidates)) == len(candidates)
    summary, grades, paired, stops = [], [], [], []
    tables = {}
    base_inputs = None
    for step in dict.fromkeys([6650, 9750, *candidates]):
        model = root / f"{step:05d}" / "ema.npy"
        if step in (6650, 9750):
            dest = REFERENCE / f"sac-{step}"
        else:
            dest = out / f"sac-{step}"
        for line in (dest / "SHA256SUMS").read_text().splitlines():
            checksum, name = line.split()
            assert sha(dest / name) == checksum
        info = json.loads((dest / "inputs.json").read_text())
        assert info.pop("ema") == sha(model) == (scan / f"{step:05d}" / "ema.sha256").read_text().strip()
        if base_inputs is None:
            base_inputs = info
        assert info == base_inputs
        verify(scan / f"{step:05d}", dest)
        data = {k: read(dest / f"{k}.tsv.gz") for k in ("summary", "slope", "free", "roads")}
        tables[step] = data
        grades.extend({"batch": step, **r} for r in slopes(data["slope"]) if r["deck"] == "both")
        for r in data["summary"]:
            half = r["half"]
            if half == "False":
                h = read(scan / f"{step:05d}" / "slope.tsv.gz")
            else:
                assert half == "True"
                h = list(hills(np.load(model), True))
            verify_hills(h, data["slope"])
            summary.append({"batch": step, **r, **free_parking(data["free"], half), **stop_stats(h)})
            stops.extend({"batch": step, **item} for item in h)
        if step == candidates[0]:
            # 核对独立复跑，包括自由球轨迹统计与绑定托盘的哈希。
            compare(dest, out / "repeat")
            (out / "repeat.sha256").write_bytes((dest / "SHA256SUMS").read_bytes())
    for step in candidates:
        for base in (6650, 9750):
            for half in ("False", "True"):
                for group in ("level", "follow", "hybrid"):
                    paired.append(
                        {"batch": step, "baseline": base, **pairs(tables[base], tables[step], half, group)}
                    )
    for name, rows in (("summary", summary), ("grades", grades), ("pairs", paired), ("stops", stops)):
        save(out / f"{name}.tsv.gz", rows)
    seal(out)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for field in ("root", "scan", "choices", "out"):
        p.add_argument(field, type=Path)
    args = p.parse_args()
    review(args.root, args.scan, args.choices, args.out)
