"""从随仓库提供的逐场表复核 D250 里程碑，无需仿真或训练环境。"""

import csv
import gzip
from collections import Counter
from pathlib import Path
from statistics import mean

REFERENCE = Path(__file__).resolve().parents[1] / "reference"
TRAY = REFERENCE / "rl2-tray"


def read(path):
    with gzip.open(path, "rt", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream, delimiter="\t"))


def scores(rows, dt):
    rows = [r for r in rows if r["dt"] == dt]
    indexed = {r["id"]: r for r in rows}
    if len(rows) != 800 or len(indexed) != len(rows):
        raise ValueError(f"{dt} ms 驾驶场缺项或编号重复")
    return indexed


def passed(row):
    return row["passed"] in ("1", "True")


def completed(row):
    return row["end"] == "time"


def within_line(row):
    return completed(row) and float(row["peak_mm"]) <= 100


def metrics(rows, keys):
    return " ".join(f"{key}={mean(float(r[key]) for r in rows):.5f}" for key in keys)


def compare(dt):
    mpc = scores([r for r in read(REFERENCE / "drive-v22-follow/profile/scores.tsv.gz")
                  if r["v22"] == "1984"], dt)
    previous = scores(read(TRAY / f"arena800_r4+rl2r-200_{dt}ms.tsv.gz"), dt)
    sac = scores(read(TRAY / f"arena800_r4+rl2r3-700_{dt}ms.tsv.gz"), dt)
    print(f"\n{dt} ms")
    for name, table in [("MPC", mpc), ("旧 SAC", previous), ("SAC", sac)]:
        if table.keys() != sac.keys() or any(
            (r["group"], r["sport"]) != (sac[k]["group"], sac[k]["sport"])
            for k, r in table.items()
        ):
            raise ValueError(f"{name} 场次、分组或档位不一致")
        rows = list(table.values())
        switch = [r for r in rows if r["group"] == "switch"]
        print(name, dict(Counter(r["end"] for r in rows)),
              "球峰达标", sum(map(within_line, rows)), "严格通过", sum(not r["issues"] for r in rows),
              "横坡跑满/达标", sum(map(completed, switch)), sum(map(within_line, switch)),
              "横滚触限", sum(float(r["roll_sat_ms"]) > 0 for r in rows))
    for name, before in [("MPC", mpc), ("旧 SAC", previous)]:
        print(name, "→ SAC")
        for label, check in [("跑满", completed), ("球峰达标", within_line)]:
            old = {k for k, r in before.items() if check(r)}
            new = {k for k, r in sac.items() if check(r)}
            print(label, "新增/丢失", len(new - old), len(old - new))
        common = [k for k in sac if completed(before[k]) and completed(sac[k])]
        fields = ["raw_v_mae", "raw_w_mae", "rms_mm", "peak_mm"]
        if before is previous:
            fields += ["bspd_rms", "bspd_peak"]
        for group in ("全部", "switch"):
            ids = [k for k in common if group == "全部" or sac[k]["group"] == group]
            print(group, "共同跑满", len(ids))
            for table in (before, sac):
                print(" ", metrics([table[k] for k in ids], fields))
    legacy = read(TRAY / f"legacy189_r4+rl2r3-700_{dt}ms.tsv.gz")
    if len(legacy) != 189:
        raise ValueError("专项清单不完整")
    print("专项通过", dict(Counter(r["group"] for r in legacy if passed(r))))


def main():
    for dt in ("1.0", "0.5"):
        compare(dt)
    for version in ("rl2r-200", "rl2r3-700"):
        rows = read(TRAY / f"public352_r4+{version}_1.0ms.tsv.gz")
        for group, n in [("regular", 156), ("challenge", 156), ("boundary", 40)]:
            block = [r for r in rows if r["group"] == group]
            if len(block) != n:
                raise ValueError(f"{version} {group} 场次不符")
            print(version, group, sum(map(passed, block)), "/", n,
                  "完赛", metrics(list(filter(completed, block)), ["ball_rms_mm"]))


if __name__ == "__main__":
    main()
