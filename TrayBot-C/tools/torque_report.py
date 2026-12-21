"""核对 D250 三档轮端额定值的全量回归，按同一工况计算得失、稳球、滑移和功率。"""
import argparse
import csv
import hashlib
import json
import math
import shlex
from collections import Counter
from itertools import combinations
from pathlib import Path
from statistics import mean

from hardware_study import ROOT, EXPLORATORY, fingerprint, manifest

RATINGS = (6, 7, 8)
FIELDS = ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae",
          "max_slip_mps", "contact_slip_rms_mps", "wheel_drive_J", "wheel_brake_J",
          "wheel_drive_peak_W", "wheel_brake_peak_W", "net_wheel_brake_peak_W")


def read(folder, nm, jobs):
    plan = json.loads((folder / "summary.json").read_bytes())
    config = json.loads((ROOT / "hardware.json").read_bytes())["d250"]
    config["wheel_motor"].update(peak=nm, continuous=nm)
    if (plan["hardware"] != "d250" or plan["spec"] != config or plan["group"] != "original"
            or plan["manifest"] != fingerprint(jobs) or plan["jobs"] != len(jobs)):
        raise ValueError(f"车型、额定曲线或路况与计划不符 {folder}")
    with (folder / "cases.csv").open() as f:
        rows = list(csv.DictReader(f))
    if [r["id"] for r in rows] != list(jobs):
        raise ValueError(f"工况缺失、重复或错序 {folder}")
    digest = hashlib.sha256()
    sensors = plan.get("sensor_version", 1)
    for r in rows:
        if int(r.get("sensor_version", 1)) != sensors:
            raise ValueError("传感器版本不一致")
        name = r["id"]
        if (shlex.split(r["cmd"]) != jobs[name] + ["--hardware", "d250", "--wheel-nm", str(nm)]
                or r["pass"] not in ("True", "False") or (r["pass"] == "True") != (not r["issues"])
                or (r["end"] != "time" and r["pass"] == "True")
                or int(r["log_frames"]) <= 0):
            raise ValueError(f"逐局命令或结果错误 {name}")
        for axis, limit in zip("LRPT", [nm, nm, 4, 4]):
            if not 0 <= float(r[f"peak_{axis}_Nm"]) <= limit + 1e-7:
                raise ValueError(f"执行器越界 {name}")
        for field in FIELDS:
            if r[field] == "" and field in ("speed_mae", "yaw_mae", "stop_mae"):
                continue
            if not math.isfinite(float(r[field])):
                raise ValueError(f"非有限指标 {name} {field}")
        r["pass"] = r["pass"] == "True"
        digest.update(f'{name}\t{r["model_sha256"]}\t{r["replay_sha256"]}\n'.encode())
    if digest.hexdigest() != plan["evidence_sha256"] or sum(r["pass"] for r in rows) != plan["all"]["passed"]:
        raise ValueError(f"逐局证据和汇总不符 {folder}")
    if nm == 6 and sensors == 1:
        old = json.loads((ROOT / "reference/hardware-study.json").read_bytes())["roads"]["d250"]
        if digest.hexdigest() != old["evidence_sha256"] or plan["all"] != old["all"]:
            raise ValueError("与上次 D250 六牛米的全量记录不同")
    return {r["id"]: r for r in rows}, digest.hexdigest()


def compare(a, b):
    if a.keys() != b.keys():
        raise ValueError("未按工况配对")
    gained = [b[k] for k in a if not a[k]["pass"] and b[k]["pass"]]
    lost = [b[k] for k in a if a[k]["pass"] and not b[k]["pass"]]
    return dict(gained=len(gained), lost=len(lost), gained_kind=Counter(r["kind"] for r in gained),
                lost_kind=Counter(r["kind"] for r in lost), losses=[r["id"] for r in lost],
                identical=sum(a[k]["replay_sha256"] == b[k]["replay_sha256"] for k in a))


def summary(data):
    base = data[6]
    out = {"pairs": {f"{a}-{b}": compare(data[a], data[b]) for a, b in combinations(RATINGS, 2)}}
    groups = {
        "regular": [k for k, r in base.items() if r["suite"] not in EXPLORATORY],
        "routes_1.2": [k for k, r in base.items() if r["suite"] == "routes" and float(r["target_mps"]) == 1.2],
        "brake": [k for k, r in base.items() if r["maneuver"] == "brake"],
        "shared": [k for k in base if all(v[k]["pass"] for v in data.values())],
    }
    for nm, table in data.items():
        r = list(table.values())
        result = dict(passed=sum(x["pass"] for x in r), end=Counter(x["end"] for x in r),
                      by_kind=Counter(x["kind"] for x in r if x["pass"]),
                      by_suite=Counter(x["suite"] for x in r if x["pass"]),
                      wheel_peak_W={f: max(float(x[f]) for x in r) for f in FIELDS if f.endswith("_W")})
        for group, keys in groups.items():
            fields = list(FIELDS)
            if group == "brake":
                fields += ["brake_time_s", "brake_distance_m", "brake_entry_mps"]
            shared = [k for k in keys if all(v[k]["pass"] for v in data.values())]
            stats = dict(count=len(keys), passed=sum(table[k]["pass"] for k in keys), shared=len(shared))
            for field in fields:
                values = [float(table[k][field]) for k in shared if all(v[k][field] for v in data.values())]
                stats[field] = mean(values) if values else None
            result[group] = stats
        out[str(nm)] = result
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path, help="包含 n6、n7、n8 全量结果的目录")
    args = p.parse_args()
    jobs = manifest()
    if len(jobs) != 2619:
        p.error("原 V2.1 清单不完整")
    versions = {json.loads((args.folder / f"n{nm}" / "summary.json").read_bytes()).get("sensor_version", 1)
                for nm in RATINGS}
    if versions not in ({1}, {2}):
        p.error("三档扭矩的传感器版本须一致")
    data, evidence = {}, {}
    for nm in RATINGS:
        data[nm], evidence[nm] = read(args.folder / f"n{nm}", nm, jobs)
    result = dict(manifest=fingerprint(jobs), evidence=evidence, **summary(data))
    if versions == {2}:
        result["sensor_version"] = 2
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
