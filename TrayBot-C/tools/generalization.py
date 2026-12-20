"""V2.1 盲测。固定取样方案，同一批命令重积分基线和候选版本。"""
import argparse
import csv
import hashlib
import itertools
import json
import random
import shlex
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import mean
from threading import Event

from v21 import ROOT, simulate


def command(kind, speed, seed, side, amplitude, length, dt, *, grade=None, start=None,
            height=830, mode="fixed_mass", sharp=False, jitter=3, drop=.05, edge=.05):
    cmd = [
        "road", "--headless", "--controller", "mpc21", "--stabilization", "recovery",
        "--terrain", kind, "--target-mps", speed, "--seed", seed, "--side", side,
        "--relief-mm", amplitude, "--length-m", length, "--dt-ms", dt,
        "--height-mm", height, "--mode", mode,
        "--perturb", "--jitter-ms", jitter, "--drop", drop, "--edge-error", edge,
    ]
    if sharp:
        cmd.append("--sharp")
    if grade is not None:
        cmd += ["--grade-deg", grade]
    if start is not None:
        cmd += ["--road-start-m", start]
    return list(map(str, cmd))


def panel():
    for i, (seed, speed, side, kind) in enumerate(itertools.product(
            (317, 509, 761, 1013), (1.8, 2.1, 2.35, 2.55), ("left", "right"), ("step", "groove"))):
        yield f"blind/panel/mpc21/{i:03}", command(
            kind, speed, seed, side, 10, .24 if kind == "step" else .22, 1)


def varied(seed, blocks):
    """每组 12 局，左右轮交换、非整档车速、随机入障位置与机构参数。"""
    rng = random.Random(seed)

    def u(lo, hi):
        return round(rng.uniform(lo, hi), 4)

    program = (
        ("step", "left"), ("step", "right"), ("step", "both"),
        ("groove", "left"), ("groove", "right"), ("groove", "both"),
        ("pit", "single"), ("pit", "both"), ("wave", "both"),
        ("grade", "both"), ("rough", "both"), ("route", "both"),
    )
    for block in range(blocks):
        for j, (kind, side) in enumerate(program):
            if side == "single":
                side = ("left", "right")[block % 2]
            if kind == "grade":
                kind = ("uphill", "downhill")[block % 2]
            speed = u(.58 if kind not in ("rough", "route") else 1., 2.98)
            grade = None
            if kind in ("step", "groove", "pit"):
                length = u(.12, .38)
                amplitude = u(3., 24.) if kind != "pit" else u(8., 74.)
            elif kind == "wave":
                length, amplitude = u(1., 2.), u(8., 60.)
            elif kind in ("rough", "route"):
                length, amplitude, grade = u(4., 5.5), u(4., 25.), u(3., 16.)
            else:
                length, amplitude, grade = u(2.3, 3.8), 10., u(3., 25.)
            yield f"blind/{kind}/mpc21/{block:03}-{j:02}", command(
                kind, speed, rng.randrange(10000, 990000), side, amplitude, length,
                .5 if (block + j) % 4 == 0 else 1,
                start=round(speed * u(1.58, 2.16), 4),
                grade=grade, height=rng.randrange(660, 1011),
                mode=("linear_density", "fixed_mass")[(block + j // 2) % 2],
                sharp=kind in ("step", "groove") and (block + j) % 2 == 0,
                jitter=u(.5, 4.), drop=u(.01, .08), edge=u(.005, .075))


def manifest(development=False):
    if development:
        return dict(varied(97133, 20))
    return dict(itertools.chain(panel(), varied(648217, 40)))


def validation_v22(seed=20261220):
    """与早期清单同分布、不同种子。为 V2.2 首轮方法比较预留。"""
    label = "validation22" if seed == 20261220 else f"validation22-{seed}"
    return {key.replace("blind/", label + "/"): cmd for key, cmd in varied(seed, 40)}


def fingerprint(jobs):
    return hashlib.sha256(json.dumps(jobs, sort_keys=True).encode()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--exe", type=Path, default=ROOT / "build/traybot")
    parser.add_argument("--tmp", type=Path)
    parser.add_argument("--jobs", type=int, default=8)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--validation-v22", nargs="?", type=int, const=20261220, metavar="SEED",
                       help="V2.2 独立 480 局，首轮种子 20261220")
    group.add_argument("--development", action="store_true", help="使用独立开发样本")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--weighted-feedback", action="store_true", help="按负载与球偏移调节附加反馈")
    modes.add_argument("--impact-feedback", action="store_true", help="评估附加俯仰反馈")
    parser.add_argument("--list", action="store_true", help="仅打印清单指纹")
    parser.add_argument("--baseline", type=Path, help="同一清单原版的 cases.csv")
    args = parser.parse_args()
    jobs = (manifest(args.development) if args.validation_v22 is None
            else validation_v22(args.validation_v22))
    identifier = fingerprint(jobs)
    if args.list:
        print(len(jobs), identifier)
        return
    args.exe = args.exe.resolve()
    if (args.out is None or not args.exe.is_file() or args.jobs < 1 or
            not args.out.resolve().is_relative_to(ROOT / "run") or args.out.exists()):
        parser.error("请指定已编译的程序、新的 run 子目录和正数并发量")
    args.keep = False
    baseline = {}
    if args.baseline:
        with args.baseline.open() as f:
            originals = list(csv.DictReader(f))
        baseline = {r["id"]: r for r in originals}
        if (len(originals) != len(jobs) or jobs.keys() != baseline.keys() or
                any(r["pass"] not in ("True", "False") for r in originals) or
                any(shlex.split(baseline[k]["cmd"]) != v for k, v in jobs.items())):
            raise ValueError("基线与本次工况不一致")
    stop = Event()
    args.out.mkdir(parents=True)

    def trial(k):
        return simulate((k, baseline.get(k)), args, stop, jobs[k])

    rows = []
    with (args.out / "cases.csv").open("x", newline="") as out, ThreadPoolExecutor(args.jobs) as pool:
        for row in pool.map(trial, jobs):
            if row is None:
                continue
            if not rows:
                writer = csv.DictWriter(out, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            rows.append(row)

    if len(rows) != len(jobs):
        raise RuntimeError("盲测结果不完整")

    def stats(group):
        result = {"count": len(group), "passed": sum(r["pass"] for r in group)}
        if baseline:
            result["gained"] = sum(r["pass"] and r["v2"] == "False" for r in group)
            result["lost"] = sum(not r["pass"] and r["v2"] == "True" for r in group)
            result["baseline_passed"] = sum(r["v2"] == "True" for r in group)
            speeds = [(float(baseline[r["id"]]["entry_mps"]), r["entry_mps"]) for r in group
                      if baseline[r["id"]]["entry_mps"] and r["entry_mps"] is not None]
            result["entry_pairs"] = len(speeds)
            result["max_entry_delta_mps"] = max((abs(a - b) for a, b in speeds), default=None)
            common = [r for r in group if r["pass"] and r["v2"] == "True"]
            result["shared"] = len(common)
            if common:
                for field in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "entry_mps"):
                    result[field] = [mean(float(baseline[r["id"]][field]) for r in common),
                                     mean(r[field] for r in common)]
        return result

    report = {"manifest": identifier, "all": stats(rows)}
    for name in sorted({r["suite"] for r in rows}):
        report[name] = stats([r for r in rows if r["suite"] == name])
    if not args.development:
        report["varied"] = stats([r for r in rows if r["suite"] != "panel"])
    (args.out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(report["all"])


if __name__ == "__main__":
    main()
