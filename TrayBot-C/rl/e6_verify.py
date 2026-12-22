"""纯标准库复核 E6 归档，不加载权重、不启动仿真。"""

import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import mean
import sys

ROOT = Path(__file__).resolve().parents[1]
REF = ROOT / "reference/rl-e6"
NAMES = dict(classical="V1", mpc="V2", mpc21="V2.1", gate="V3-D", dagger="DAgger", ppo="PPO")
FAMILY = dict(
    motion="平地动作",
    slope="坡道",
    uphill="上坡",
    downhill="下坡",
    step="台阶",
    groove="沟槽",
    pit="凹坑",
    wave="起伏",
    rough="粗糙",
    route="混合",
    push="冲量",
    payload="未知载荷",
    grip="摩擦",
    delay="感知与驱动",
    combined="组合",
)
LABELS = dict(regular="常规", challenge="挑战", boundary="边界")
SUB = dict(all="全体", prefix="共同时段", complete="共同完赛", **{"pass": "共同通过"})


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f, delimiter="\t"))


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def group(rows):
    d = {}
    for r in rows:
        k = (r["arm"], r["id"])
        require(k not in d, k)
        d[k] = r
    return d


def evaluate(path, plan, expected):
    rows = group(read(path / "scores.tsv"))
    prefix = group(read(path / "prefix.tsv"))
    arms = set(a for a, _ in rows)
    require(
        len(rows) == len(plan) * expected and len(arms) == expected and len(prefix) == len(plan) * 6, path
    )
    passed = {k for k, r in rows.items() if r["passed"] == "True"}
    complete = {k for k, r in rows.items() if r["end"] == "time"}
    for k, r in rows.items():
        ok = (
            k in complete
            and r["covered"] == "True"
            and all(
                float(r[f]) <= v
                for f, v in [
                    ("ball_rms_mm", 30),
                    ("ball_peak_mm", 100),
                    ("speed_mae", 0.1),
                    ("yaw_mae", 0.1),
                    ("stop_mae", 0.05),
                ]
            )
        )
        require((k in passed) == ok and ok == (not r["issues"]), k)
    for i in plan:
        limit = min(float(rows[a, i]["duration_s"]) for a in NAMES)
        for a in NAMES:
            r = prefix[a, i]
            require(
                math.isclose(float(r["duration_s"]), limit)
                and float(r["ball_peak_mm"]) <= float(rows[a, i]["ball_peak_mm"]) + 1e-9,
                i,
            )
    metrics = read(path / "metrics.tsv")
    families = read(path / "groups.tsv")
    for tier, label in LABELS.items():
        ids = [i for i in plan if i.startswith(tier + "/")]
        sets = {
            "all": ids,
            "prefix": ids,
            "complete": [i for i in ids if all((a, i) in complete for a in NAMES)],
            "pass": [i for i in ids if all((a, i) in passed for a in NAMES)],
        }
        print(f"\n### {label}组\n")
        print("| 工况 | 场数 | V1 | V2 | V2.1 | V3-D | DAgger | PPO |")
        print("|---|---:|---:|---:|---:|---:|---:|---:|")
        for family, title in FAMILY.items():
            g = [
                i
                for i in ids
                if i.split("/")[1] == family
                or (
                    family in ("uphill", "downhill")
                    and i.split("/")[1] == "slope"
                    and plan[i]["kind"] == family
                )
            ]
            if not g:
                continue
            values = []
            for a in NAMES:
                f = next(r for r in families if (r["tier"], r["family"], r["arm"]) == (tier, family, a))
                n = sum((a, i) in passed for i in g)
                early = sum((a, i) not in complete for i in g)
                require(int(f["passed"]) == n and int(f["early"]) == early and int(f["n"]) == len(g), f)
                values.append(f"{n} ({early})" if early else str(n))
            print("|", " | ".join([title, str(len(g)), *values]), "|")
        print(
            "\n| 样本 | 方案 | 场数 | 存活 s | 球 RMS / 峰 mm | 速度 | 偏航 | 停车 | 入段 | 倾角 ° | 饱和 % | 正 / 负功 J |"
        )
        print("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
        for sub, name in SUB.items():
            for a, model in NAMES.items():
                m = next(r for r in metrics if (r["tier"], r["subset"], r["arm"]) == (tier, sub, a))
                data = [(prefix if sub == "prefix" else rows)[a, i] for i in sets[sub]]
                require(int(m["n"]) == len(data), m)
                for k, v in m.items():
                    if k == "arm" or k not in data[0]:
                        continue
                    vals = [float(r[k]) for r in data if r[k]]
                    require((not vals and not v) or math.isclose(mean(vals), float(v), abs_tol=1e-10), (a, k))
                    if k + "_n" in m:
                        require(len(vals) == int(m[k + "_n"]), k)

                def show(key, digits=4, row=m):
                    count = row.get(key + "_n", row["n"])
                    return (f"{float(row[key]):.{digits}f}" if row[key] else "—") + (
                        f" ({count})" if count != row["n"] else ""
                    )

                print(
                    "|",
                    " | ".join(
                        [
                            name,
                            model,
                            m["n"],
                            show("duration_s", 2),
                            show("ball_rms_mm", 2) + " / " + show("ball_peak_mm", 2),
                            show("speed_mae"),
                            show("yaw_mae"),
                            show("stop_mae"),
                            show("entry_mps", 3),
                            show("max_tilt_deg", 2),
                            f"{float(m['saturation_fraction']) * 100:.2f}",
                            show("positive_J", 2) + " / " + show("negative_J", 2),
                        ]
                    ),
                    "|",
                )
        for r in read(path / "pairs.tsv"):
            if r["tier"] != tier:
                continue
            x, y = r["base"], r["model"]
            for key, left, right in [("gains", x, y), ("losses", y, x)]:
                require(
                    r[key] == ",".join(i for i in ids if (left, i) not in passed and (right, i) in passed), r
                )


def main():
    manifest = json.loads((REF / "freeze.json").read_text())
    for file, sha in manifest["hashes"].items():
        require(hashlib.sha256((ROOT / file).read_bytes()).hexdigest() == sha, file)
    print(
        "# E6 分层明细\n\n[主报告](../../docs/V4-E6.md)说明实验和判据。分类表给出通过数，括号为提前终止数，省略表示零。上坡和下坡是坡道的子集。"
    )
    print(
        "\n指标表按场平均，球峰和最大倾角也先逐场取峰。速度、停车、入段用 m/s，偏航用 rad/s。指标后括号给出可用场数，省略表示样本齐全。共同时段按每场最早终止时刻截齐。"
    )
    for name, title, path, n in [
        ("public", "公开", ROOT / "reference/course-v1/plan.jsonl", 10),
        ("blind", "留出", REF / "blind.jsonl", 6),
    ]:
        print(f"\n## {title}组\n")
        print(
            f"逐场见[实测表]({name}/scores.tsv)和[共同时段]({name}/prefix.tsv)。按类查看[终止、存活时间和得失]({name}/groups.tsv)，按方案查看[分轴力矩及抖动]({name}/metrics.tsv)和[两两得失]({name}/pairs.tsv)。"
        )
        cases = list(map(json.loads, path.read_text().splitlines()))
        if name == "blind":
            require(
                hashlib.sha256(json.dumps(cases, sort_keys=True).encode()).hexdigest()
                == manifest["manifest"],
                name,
            )
        evaluate(REF / name, {c["id"]: c["spec"] for c in cases}, n)
    print("E6 tables verified", file=sys.stderr)


if __name__ == "__main__":
    main()
