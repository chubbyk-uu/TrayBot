"""V2.2 自由球常规回归。沿用 V7.6 的开发工况和分组判据，逐项核对原生 V2.1。"""

import argparse
import hashlib
import json
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import v76_native as native
from e6 import REF, ROOT, check, problems
from manual import fingerprint, measure
from v76tray_eval import cases
from v8_archive import read, save, seal, sha

SIZES = dict(M3=30, brake=13, slalom=26, stand=24, standard=20, park=18, restart=6, road=48)
FLAT = ("M3", "brake", "slalom")
SCRIPT = (*FLAT, "road")
REFERENCE = REF / "rl-v76/pure/free-mpc.tsv"


def plan():
    tasks = []
    for name, spec, cmd in cases():
        group = name.split("/")[0]
        if group == "manual" and not spec["sport"] and not spec["id"].startswith("pad"):
            group = "standard"
        if group in SIZES:
            tasks.append((group, name, spec, cmd))
    check(Counter(t[0] for t in tasks) == SIZES, "开发工况变更")
    check(len({t[1] for t in tasks}) == len(tasks), "开发工况重名")
    return tasks


def simulate(task, half, mask):
    _, name, spec, cmd = task
    if cmd is not None:
        spec = dict(kind="flat", speed=1.2, seed=spec["seed"], sport=spec["sport"], arena=spec["arena"])
    else:
        cmd = np.empty((0, 2))
    s = dict(spec, half=half)
    raw, x = native.mpc_eval(str(ROOT), json.dumps(s, allow_nan=False), cmd, mask)
    m = json.loads(raw)
    check(m["valid"] and m["end"] != "numeric" and np.isfinite(x).all(), name)
    skip = int(half and not s.get("audit"))
    check(len(x) == (m["counts"]["physics"] + skip) // (1 + skip), name)
    check(sum(m["mpc"]["status"].values()) == m["counts"]["outer"], name)
    return m, x


def detail(task, half, mask):
    """保留路测片段的物理步时间。参考和请求在拍首，真值与接触在步末。"""
    g, name, spec, cmd = task
    check(g == "road", "仅支持开发道路")
    m, x = simulate((g, name, dict(spec, audit=True), cmd), half, mask)
    check(np.isclose(m["ball_peak_mm"], 1000*np.hypot(x[:, 2], x[:, 3]).max()), name)
    for i, t in enumerate(x):
        yield dict(id=name, mask=mask, half=half, start_us=i*(500 if half else 1000),
                   ref_v=t[8], ref_w=t[9], left=t[18], right=t[19], pitch=t[20], roll=t[21],
                   applied_roll=t[17], nl=t[29], nr=t[30], v=t[6], yaw=t[7], bx=t[2], by=t[3])


def score(task, half, mask):
    group, name, spec, cmd = task
    m, x = simulate(task, half, mask)
    status = m["mpc"]["status"]
    r = dict(mask=mask, half=half, group=group, id=name, seed=spec["seed"],
             target=spec.get("speed") if group in SCRIPT else None,
             end=m["end"], seconds=m["duration_s"], rms=m["ball_rms_mm"], peak=m["ball_peak_mm"],
             speed=m["speed_mae"], yaw=m["yaw_mae"], stop=m["stop_mae"], tilt=m["max_tilt_deg"],
             entry=m.get("road", {}).get("entry_mps"), outer=m["counts"]["outer"],
             fallback=m["mpc"]["fallback"], timeout=status["timeout"],
             no_solution=status["no_solution"], invalid=status["invalid"])
    if cmd is not None:
        u = measure(spec, str(mask), half, m, x, cmd)
        for key in ("passed", "issues", "speed", "yaw", "raw_v", "raw_w", "stop", "torque3", "angle1"):
            r[key] = u[key]
    elif group in ("stand", "park"):
        # 与 v76tray_eval 一致，驻车看末 24 s 的 50 Hz 关节角，不用车身俯仰代替。
        r["net_mm"] = 1000 * np.linalg.norm(x[-1, 10:12])
        if m["end"] == "time":
            r["pitch"], r["roll"] = np.rad2deg(x[19::20][-1200:, :2].std(0))
        r["passed"] = m["end"] == "time" and bool(
            r["rms"] < 10 if group == "stand" else r["net_mm"] < 10 and r["pitch"] < .2)
        r["issues"] = "" if r["passed"] else m["end"] if m["end"] != "time" else group
    else:
        # 平地 M3 没有 road 字段。按原生阈值核对，不替换原生通过判定。
        issues = problems(m if "road" in m else dict(m, road={"covered": True}))
        check(m["pass"] == (not issues), (name, issues))
        r.update(passed=m["pass"], issues="|".join(issues))
    return r


def verify(row, archive):
    """原生 E6 已归档平地 69 和开发道路 48，所有已有列逐字核对。"""
    if row["mask"] == 0 and row["group"] in SCRIPT:
        ref = archive[str(row["half"]), row["id"]]
        for k, v in ref.items():
            check(("" if row[k] is None else str(row[k])) == v, (row["id"], k, row[k], v))


def protocol(tasks):
    # 原生 V2.1 没有学习权重。车型、物理配置、评分、种子、初值和原始手柄序列均须一致。
    data = [(group, name, spec, fingerprint(cmd) if cmd is not None else None)
            for group, name, spec, cmd in tasks]
    plan_bytes = json.dumps(data, allow_nan=False, sort_keys=True).encode()
    files = ("traybot.json", "hardware.json", "boxes_mm.json", "src/eval.cpp", "rl/v761.cpp",
             "rl/trial.hpp", "rl/manual.py")
    return dict(protocol=1, hardware="d250", controller="mpc21", stabilization="recovery",
                weights=None, dt_ms=[1., .5], cases=len(tasks), reference=sha(REFERENCE),
                plan=hashlib.sha256(plan_bytes).hexdigest(), inputs={f: sha(ROOT / f) for f in files})


def load_baseline(root, tasks, archive):
    checks = {name: digest for digest, name in
              (line.split("  ", 1) for line in (root/"SHA256SUMS").read_text().splitlines())}
    for name in ("protocol.json", "summary.tsv", "scores.tsv.gz"):
        check(sha(root/name) == checks[name], ("V2.1 校验失败", name))
    check(json.loads((root/"protocol.json").read_text()) == protocol(tasks), "V2.1 配置或工况不一致")

    def parse(k, v):
        if k in ("group", "id", "end", "issues"):
            return v
        if v in ("True", "False"):
            return v == "True"
        return json.loads(v) if v else None

    rows = [{k: parse(k, v) for k, v in r.items()} for r in read(root/"scores.tsv.gz")]
    expected = [(0, half, g, name, spec["seed"]) for half in (False, True) for g, name, spec, _ in tasks]
    check([(r["mask"], r["half"], r["group"], r["id"], r["seed"]) for r in rows] == expected,
          "须提供双步长、完整且仅含 mask=0 的原生基线")
    for row in rows:
        verify(row, archive)
    return rows


def compare(rows):
    old = {(r["half"], r["id"]): r for r in rows if not r["mask"]}
    for r in rows:
        base = old[r["half"], r["id"]]
        r["gain"] = int(r["passed"]) - int(base["passed"])
        r["complete_gain"] = int(r["end"] == "time") - int(base["end"] == "time")
    for mask in sorted({r["mask"] for r in rows}):
        for half in (False, True):
            batch = [r for r in rows if r["mask"] == mask and r["half"] == half]
            groups = {g: [r for r in batch if r["group"] == g] for g in SIZES}
            groups["flat"] = [r for r in batch if r["group"] in FLAT]
            groups["M3-fast"] = [r for r in groups["M3"] if r["target"] == 3]
            for group, cases_ in groups.items():
                if not cases_:
                    continue
                report = dict(mask=mask, half=half, group=group, n=len(cases_),
                              passed=sum(r["passed"] for r in cases_),
                              complete=sum(r["end"] == "time" for r in cases_),
                              saved=sum(r["gain"] > 0 for r in cases_),
                              lost=sum(r["gain"] < 0 for r in cases_),
                              new_failure=sum(r["complete_gain"] < 0 for r in cases_))
                for k in ("outer", "fallback", "timeout", "no_solution", "invalid"):
                    report[k] = sum(r[k] for r in cases_)
                for k in ("net_mm", "pitch", "roll", "peak"):
                    report["max_" + k] = max((r[k] for r in cases_ if r.get(k) is not None), default=None)
                paired = [(old[half, r["id"]], r) for r in cases_ if r["passed"] and r["gain"] == 0]
                report["shared"] = len(paired)
                for k in ("rms", "peak", "speed", "yaw", "stop"):
                    for i, prefix in enumerate(("base_", "new_")):
                        values = [p[i][k] for p in paired if all(q[k] is not None for q in p)]
                        report[prefix+k] = np.mean(values) if values else None
                yield report


def run(out, masks, workers, baseline=None):
    masks = list(dict.fromkeys([0, *masks]))
    check(all(0 <= m < 32768 and (m & 24576) != 24576 for m in masks), "无效 V2.2 试验位")
    archive = {(r["half"], r["id"]): r for r in read(REFERENCE)}
    check(len(archive) == 234, "原生 V2.1 对照表不全")
    tasks = plan()
    rows = load_baseline(baseline, tasks, archive) if baseline else []
    out.mkdir(parents=True)
    (out/"protocol.json").write_text(json.dumps(protocol(tasks), indent=2, sort_keys=True)+"\n")
    with ThreadPoolExecutor(workers) as pool:
        for mask in masks:
            if baseline and not mask:
                continue
            jobs = [(task, half, mask) for half in (False, True) for task in tasks]
            for r in pool.map(lambda job: score(*job), jobs):
                verify(r, archive)
                rows.append(r)
            save(out/"scores.tsv.gz", rows)
            print("mask", mask, len(jobs), "replays", flush=True)
    summary = list(compare(rows))
    save(out/"summary.tsv", summary)
    save(out/"scores.tsv.gz", rows)
    seal(out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--workers", type=int, default=16)
    parser.add_argument("--masks", nargs="+", type=int, default=[0])
    parser.add_argument("--baseline", type=Path, help="复用已校验的 mask=0 独立目录，默认重跑")
    parser.add_argument("--detail", help="单独导出指定开发道路的逐物理步轨迹，out 为 .tsv.gz 文件")
    args = parser.parse_args()
    if args.detail:
        task = next((t for t in plan() if t[1] == args.detail), None)
        check(task is not None and task[0] == "road", "请选择已有的开发道路 ID")
        save(args.out, [row for half in (False, True) for mask in dict.fromkeys([0, *args.masks])
                        for row in detail(task, half, mask)])
    else:
        run(args.out, args.masks, args.workers, args.baseline)
