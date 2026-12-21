"""核对两份完整的 D250 同场对照。每个指标按基线、候选顺序列出。"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import mean

from course import FIELDS, METRICS, groups
from course_cases import VERSION, cases, fingerprint


def read(folder):
    if folder.suffix == ".tsv":
        catalog = json.loads((folder.parent/"runs.json").read_text())
        matches = [item for item in catalog.values() if item["table"] == folder.name]
        if len(matches) != 1 or matches[0]["table_sha256"] != hashlib.sha256(folder.read_bytes()).hexdigest():
            raise ValueError(f"表格与记录不符 {folder}")
        config = matches[0]
        config["cases"] = [json.loads(line) for line in (folder.parent/"plan.jsonl").read_text().splitlines()]
        path = folder
    else:
        config = json.loads((folder/"plan.json").read_text())
        path = folder/"cases.tsv"
    plan = cases()
    if (config["version"] != VERSION or config["manifest"] != fingerprint(plan)
            or config["single"] is not None or config["cases"] != plan):
        raise ValueError(f"需要同版本的整组工况 {folder}")
    with path.open() as f:
        table = csv.DictReader(f, delimiter="\t")
        if table.fieldnames != list(FIELDS):
            raise ValueError(f"列名不一致 {folder}")
        rows = list(table)
    if [r["id"] for r in rows] != [r["id"] for r in plan]:
        raise ValueError(f"工况缺失、重复或顺序错误 {folder}")
    for r in rows:
        if (r["pass"] not in ("True", "False") or (r["pass"] == "True") != (not r["issues"])
                or r["end"] == "numeric" or (r["end"] != "time" and not r["issues"])):
            raise ValueError(f"评分记录异常 {r['id']}")
        r["pass"] = r["pass"] == "True"
        for key in METRICS:
            if r[key] == "" and (key == "entry_mps" or r["end"] != "time"):
                r[key] = None
            else:
                r[key] = float(r[key])
                if not math.isfinite(r[key]):
                    raise ValueError(f"指标无效 {r['id']} {key}")
    return config, groups(rows)


def paired(base, trial):
    if [r["id"] for r in base] != [r["id"] for r in trial]:
        raise ValueError("两组编号不一致")
    pairs = list(zip(base, trial))
    result = dict(count=len(pairs), passed=[sum(r["pass"] for r in rows) for rows in (base, trial)],
                  gained=[b["id"] for a, b in pairs if b["pass"] and not a["pass"]],
                  lost=[b["id"] for a, b in pairs if a["pass"] and not b["pass"]])
    for key, common in (("completed", [(a, b) for a, b in pairs if a["end"] == b["end"] == "time"]),
                        ("passed", [(a, b) for a, b in pairs if a["pass"] and b["pass"]])):
        stats = {"count": len(common)}
        for field in METRICS:
            if common and all(r[field] is not None for pair in common for r in pair):
                stats[field] = [mean(r[field] for r in column) for column in zip(*common)]
        result["common_"+key] = stats
    return result


def compare(base, trial):
    a, left = read(base)
    b, right = read(trial)
    for key in ("hardware", "wheel_nm", "stabilization", "inputs"):
        if a[key] != b[key]:
            raise ValueError(f"配置不匹配 {key}")
    return dict(controllers=[a["controller"], b["controller"]], manifest=a["manifest"],
                results={k: paired(part, right[k]) for k, part in left.items()})


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("baseline", type=Path, help="本地运行目录或留档的 TSV 文件")
    p.add_argument("candidate", type=Path, help="本地运行目录或留档的 TSV 文件")
    args = p.parse_args()
    print(json.dumps(compare(args.baseline, args.candidate), indent=2, allow_nan=False))
