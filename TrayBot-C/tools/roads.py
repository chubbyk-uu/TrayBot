#!/usr/bin/env python3
"""在测试前固定路况和评分方式。所有物理与控制计算都由原生程序完成。"""

import argparse
import csv
import itertools
import json
import math
import os
import shlex
import subprocess
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

from run_paths import new_run_target


@dataclass(frozen=True)
class Case:
    kind: str
    value: float = 0
    speed: float = 1.2
    side: str = "both"
    length: float = 0
    extra: str = ""
    tag: str = ""

    @property
    def key(self):
        fields = [self.kind, f"{self.value:g}", self.side, f"v{self.speed:g}"]
        if self.length:
            fields.append(f"l{self.length:g}")
        if self.tag:
            fields.append(self.tag)
        return "-".join(fields)

    def flags(self):
        flags = ["--terrain", self.kind, "--target-mps", str(self.speed), "--side", self.side]
        if self.value:
            option = "--grade-deg" if self.kind in SLOPES else "--relief-mm"
            flags.extend([option, str(self.value)])
        if self.length:
            flags.extend(["--length-m", str(self.length)])
        return flags + shlex.split(self.extra)


SLOPES = ("uphill", "downhill")
SIDES = ("both", "left", "right")
VERSIONS = {"v1": "classical", "v2": "mpc"}
COURSE = (
    Case("flat"),
    Case("uphill", 8),
    Case("downhill", 8),
    Case("wave", 20),
    Case("step", 10),
    Case("groove", 10),
    Case("pit", 20, side="left"),
    Case("rough", 10),
)


def nominal():
    for v in (0.6, 1.2):
        yield Case("flat", speed=v)
        for kind, grade in itertools.product(SLOPES, (4, 8, 12)):
            yield Case(kind, grade, v)
        for height in (10, 20, 30):
            yield Case("wave", height, v)
        for kind, side, h in itertools.product(("step", "groove", "pit"), SIDES, (5, 10)):
            yield Case(kind, 2 * h if kind == "pit" else h, v, side)
        yield Case("groove", 10, v, length=0.22)
        yield Case("rough", 10, v, length=4 if v == 0.6 else 6)


def combined():
    # 转弯时两轮在斜坡上的高度不同。制动试验把坡顶或坡底布置在减速段。
    for kind, grade, turn in itertools.product(SLOPES, (4, 8, 12), (-0.6, 0.6)):
        yield Case(
            kind,
            grade,
            length=2.6,
            extra=f"--maneuver turn --yaw-radps {turn}",
            tag="turn-l" if turn > 0 else "turn-r",
        )
    for kind in SLOPES:
        yield Case(
            kind, 8, length=2.4, extra="--road-start-m 7.4 --maneuver brake --yaw-radps 0", tag="brake"
        )
    for kind, h in (("wave", 15), ("wave", 30), ("step", 5), ("step", 10), ("groove", 10)):
        for turn in (-0.6, 0.6):
            cmd = f"--maneuver slalom --yaw-radps {turn}"
            if kind != "wave":
                cmd += " --road-start-m 3.6"
            yield Case(
                kind, h, length=1.3 if kind == "wave" else 0, extra=cmd, tag="s-l" if turn > 0 else "s-r"
            )
    for h in (5, 15, 20):
        yield Case("rough", h)
    for v in (0.8, 1.8):
        yield Case("rough", 10, v, length=4 if v == 0.8 else 6)


def geometry():
    for height, mode in itertools.product((630, 780, 1030), ("fixed_mass", "linear_density")):
        for c in COURSE:
            yield Case(
                c.kind,
                c.value,
                side=c.side,
                extra=f"--height-mm {height} --mode {mode}",
                tag=f"h{height}-{mode}",
            )


def disturbed():
    for seed in range(20):
        for c in (*COURSE[1:], Case("step", 10, side="right")):
            # 与 M4 同样的初始抽样，另叠加光幕帧丢失、边界离散误差和时延抖动。
            yield Case(
                c.kind,
                c.value,
                side=c.side,
                tag=f"seed{seed:02d}",
                extra=f"--perturb --seed {seed} --drop .05 --jitter-ms 3 --edge-error .05",
            )


def resolution():
    for c in (
        Case("step", 10),
        Case("step", 10, side="left"),
        Case("groove", 10, side="right"),
        Case("pit", 20, side="right"),
        Case("pit", 30, side="left"),
        Case("step", 10, 2, "left"),
        Case("step", 10, 2, "right"),
        Case("rough", 10),
        Case("uphill", 12),
        Case("downhill", 12),
        Case("wave", 30),
    ):
        dx = 20 if c.kind in (*SLOPES, "wave") else 5
        for label, cmd in (
            ("base", ""),
            ("half", "--dt-ms .5"),
            ("fine", f"--mesh-mm {dx}"),
            ("both", f"--dt-ms .5 --mesh-mm {dx}"),
            ("early", f"--road-start-m {2 * c.speed - 0.11:g}"),
            ("late", f"--road-start-m {2 * c.speed + 0.17:g}"),
        ):
            yield Case(c.kind, c.value, c.speed, c.side, extra=cmd, tag=label)
        if c.kind == "pit":
            for dy in (25, 10):
                yield Case(c.kind, c.value, c.speed, c.side, extra=f"--mesh-y-mm {dy}", tag=f"dy{dy}")


def limits():
    # 各挡独立评测，即使低挡失败也不跳过后续工况。
    for v in (0.6, 1.2, 2, 3):
        yield Case("flat", speed=v)
        for grade, kind in itertools.product(
            (2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30), SLOPES
        ):
            yield Case(kind, grade, v)
        for h, length in itertools.product((5, 10, 20, 30, 40, 50, 70, 100), (1.0, 2.0)):
            yield Case("wave", h, v, length=length)
        for h, side in itertools.product((2, 5, 10, 15, 20, 25, 30, 40), SIDES):
            yield Case("step", h, v, side)
        for h, length in itertools.product((5, 10, 20, 30, 50, 80), (0.10, 0.22, 0.40)):
            yield Case("groove", h, v, length=length)
        for h, side in itertools.product((10, 20, 30), ("left", "right")):
            yield Case("groove", h, v, side, 0.22)
        for h, length, side in itertools.product((5, 10, 20, 30, 40, 50, 80), (0.24, 0.40), SIDES):
            yield Case("pit", h, v, side, length)
        for h in (5, 10, 15, 20, 30, 40):
            yield Case("rough", h, v, length=4 if v == 0.6 else 6)


def routes():
    # 在同一段起坡、下坡上布置凸台、横槽、交错坑和双周期波。各段之间不复位。
    for speed, grade, high in itertools.product((0.8, 1.2, 1.6, 2.0), (4, 8, 12, 16), (5, 10, 15, 20)):
        yield Case(
            "route",
            high,
            speed,
            length=4 if speed == 0.8 else 6,
            extra=f"--grade-deg {grade}",
            tag=f"g{grade}",
        )


def sharp():
    # 直角边使用真实箱体。选择与高度场极限组相同的宽度和幅值便于回查。
    for v, side in itertools.product((0.6, 1.2, 2, 3), SIDES):
        for h in (2, 5, 10, 15, 20, 25, 30, 40):
            yield Case("step", h, v, side, extra="--sharp")
        for length in (0.10, 0.22):
            for depth in (5, 10, 20, 30, 50, 80):
                yield Case("groove", depth, v, side, length, extra="--sharp")
        if v in (1.2, 2):
            for kind, length in (("step", 0), ("groove", 0.10), ("groove", 0.22)):
                yield Case(kind, 10, v, side, length, "--sharp --dt-ms .5", "half")
                yield Case(kind, 10, v, side, length, f"--sharp --road-start-m {2 * v + 0.033:g}", "shift")


def approach():
    # 参数冻结后再跑。每个速度、轮迹和边缘类型分别用两种步长复测三组入射条件。
    for i in range(6, 16):
        v = i / 5
        for kind, h, length in (("step", 10, 0.24), ("groove", 10, 0.22), ("pit", 20, 0.24)):
            for box in (False,) if kind == "pit" else (False, True):
                for side, (shift, seed), dt in itertools.product(
                    ("left", "right"), ((-0.09, 2201), (0.0, 0), (0.13, 2202)), (1.0, 0.5)
                ):
                    flags = f"--road-start-m {2 * v + shift:g} --dt-ms {dt:g}"
                    if box:
                        flags += " --sharp"
                    if seed:
                        flags += f" --perturb --seed {seed} --jitter-ms 3 --drop .05 --edge-error .05"
                    surface = "box" if box else "grid"
                    yield Case(kind, h, v, side, length, flags, f"{surface}-{seed}-dt{dt:g}")


def phase():
    # 正式批次之后的独立对照。只改变左轮凸台的起点与扰动组合，固定评分窗口。
    for v, sharp, seed, shift in itertools.product(
        (0.6, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2),
        (False, True),
        (0, 2201),
        (-600, -300, -90, 0, 130, 300, 600),
    ):
        flags = f"--road-start-m {2 * v + shift / 1000:g}"
        if sharp:
            flags += " --sharp"
        if seed:
            flags += f" --perturb --seed {seed} --jitter-ms 3 --drop .05 --edge-error .05"
        surface = "box" if sharp else "grid"
        yield Case("step", 10, v, "left", 0.24, flags, f"{surface}-{seed}-x{shift:+d}")


def maneuvers():
    for i in range(1, 11):
        v = round(i * 0.3, 1)
        yield Case("flat", speed=v, extra="--maneuver brake --yaw-radps 0", tag="brake")
        for w in (0.6, -0.6):
            yield Case(
                "flat",
                speed=v,
                extra=f"--maneuver slalom --yaw-radps {w}",
                tag="slalom-l" if w > 0 else "slalom-r",
            )


def impulses():
    # 固定世界坐标、固定 5.000～5.050 s、固定作用点 O，积分冲量由真实施力记录核对。
    for axis, sign, value in itertools.product(
        ("x", "y"), (-1, 1), (0.25, 0.5, 1, 1.5, 2, 2.5, 3, 4, 6, 8, 10)
    ):
        yield Case("flat", extra=f"--push-{axis}-ns {sign * value}", tag=f"{axis}{sign * value:+g}")
        if value in (1, 3):
            yield Case(
                "flat",
                extra=f"--push-{axis}-ns {sign * value} --dt-ms .5",
                tag=f"{axis}{sign * value:+g}-half",
            )


def uncertainty():
    for c in (Case("flat", extra="--maneuver turn"), Case("uphill", 8), Case("rough", 10)):
        for kg in (0, 0.1, 0.25, 0.5, 0.75, 1, 1.5, 2, 3, 4):
            yield Case(c.kind, c.value, extra=f"{c.extra} --payload-kg {kg}", tag=f"kg{kg}")
        for which in ("wheel", "ball"):
            for mu in (0.025, 0.05, 0.1, 0.2, 0.3, 0.4, 0.6, 0.8, 1.0, 1.2):
                yield Case(c.kind, c.value, extra=f"{c.extra} --{which}-mu {mu}", tag=f"{which}{mu}")


def holdout():
    # 只在控制器和计分程序冻结后运行，禁止据此调参。与 0～19 号开发样本不重叠。
    for seed in range(1100, 1120):
        w = 0.6 if seed % 2 == 0 else -0.6
        for c in (
            Case("flat", extra=f"--maneuver turn --yaw-radps {w}"),
            *COURSE[1:],
            Case("step", 10, side="right"),
            Case("route", 10, extra="--grade-deg 8"),
        ):
            yield Case(
                c.kind,
                c.value,
                side=c.side,
                tag=f"seed{seed}",
                extra=f"{c.extra} --perturb --seed {seed} --drop .05 --jitter-ms 3 --edge-error .05",
            )


def transfer():
    # 复用同一组扰动跑两种积分步长。测试集预先固定，不按其结果调参。
    features = (
        ("step", False),
        ("step", True),
        ("groove", False),
        ("groove", True),
        ("pit", False),
        ("route", False),
    )
    for i, speed in enumerate((1.2, 1.5, 1.75, 2.05, 2.3, 2.7)):
        for j, (kind, sharp) in enumerate(features):
            for lane, side in enumerate(("left", "right")):
                seed = 3600 + 12 * i + 2 * j + lane
                size = (i + lane) % 2
                height, length = (8, 0.17) if size == 0 else (12, 0.27)
                flags = "--sharp " if sharp else ""
                if kind == "pit":
                    height, length = (16, 0.20) if size == 0 else (24, 0.32)
                elif kind == "route":
                    side = "both"
                    length = (4.8, 5.6)[size]
                    flags += f"--grade-deg {(6, 14)[lane]} "
                shift = (-0.23, 0.19, 0.07)[(i + j + lane) % 3]
                flags += f"--road-start-m {2 * speed + shift:g} --perturb --seed {seed} "
                flags += "--drop .05 --jitter-ms 3 --edge-error .05"
                for dt in (1, 0.5):
                    yield Case(
                        kind,
                        height,
                        speed,
                        side,
                        length,
                        f"{flags} --dt-ms {dt}",
                        f"seed{seed}-dt{dt:g}",
                    )


SUITES = {
    "smoke": lambda: COURSE,
    "nominal": nominal,
    "combined": combined,
    "geometry": geometry,
    "disturbed": disturbed,
    "resolution": resolution,
    "limits": limits,
    "routes": routes,
    "maneuvers": maneuvers,
    "impulses": impulses,
    "uncertainty": uncertainty,
    "holdout": holdout,
    "sharp": sharp,
    "approach": approach,
    "phase": phase,
    "transfer": transfer,
}
EXPLORATORY = {
    "limits",
    "routes",
    "maneuvers",
    "impulses",
    "uncertainty",
    "sharp",
    "approach",
    "phase",
    "transfer",
}


def problems(j):
    errors = []
    if j["end"] != "time":
        errors.append(j["end"])
    if not j["road"]["covered"]:
        errors.append("missed")
    for key, limit in (
        ("ball_rms_mm", 30),
        ("ball_peak_mm", 100),
        ("speed_mae", 0.1),
        ("yaw_mae", 0.1),
        ("stop_mae", 0.05),
    ):
        if j[key] is not None and j[key] > limit:
            errors.append(key)
    return errors


def summarize(job, j, *, wheel_limit=4.0):
    suite, key, version, args = job
    if "tilt_study" in j or "drive_probe" in j.get("trial", {}):
        raise ValueError("倾角和驱动诊断不能计入正式路测")
    r = j["road"]
    errors = problems(j)
    if (
        not j["valid"]
        or j["pass"] != (not errors)
        or j["log_drops"]
        or j["counts"]["physics"] != j["log_frames"]
    ):
        raise ValueError("记录不完整或评分不一致")
    limits = [wheel_limit, wheel_limit, 4., 4.]
    ceiling = 8 if j.get("trial", {}).get("hardware") == "d250" else 6
    if (not 0 < wheel_limit <= ceiling or len(j["peak_Nm"]) != 4 or
            any(not math.isfinite(v) or abs(v) > limit + 1e-7
                for v, limit in zip(j["peak_Nm"], limits))):
        raise ValueError("实际力矩越界")
    if suite == "impulses":
        for axis, applied in zip(("x", "y"), r["pulse_Ns"]):
            flag = f"--push-{axis}-ns"
            expected = float(args[args.index(flag) + 1]) if flag in args else 0
            if abs(applied - expected) > 1e-8:
                raise ValueError("冲量积分与工况不符")
    row = {
        "suite": suite,
        "case": key,
        "version": version,
        "issues": "|".join(errors),
        "peak_Nm": max(j["peak_Nm"]),
        "wheel_unload_ms": max(r["longest_unload_ms"][:2]),
        "ball_flight_ms": r["longest_unload_ms"][2],
        "normal_N": max(r["peak_normal_N"]),
        "fallback": j.get("mpc", {}).get("fallback", 0),
        "cmd": shlex.join(args),
    }
    for k in ("solved", "no_measurement", "stale", "timeout", "invalid", "no_solution", "waiting"):
        row["mpc_" + k] = j.get("mpc", {}).get("status", {}).get(k, 0)
    for motor, peak, rms in zip("LRPT", j["peak_Nm"], j["rms_Nm"]):
        row[f"peak_{motor}_Nm"] = peak
        row[f"rms_{motor}_Nm"] = rms
    for name in ("positive_J", "negative_J"):
        row[name] = sum(j["cost"][name])
    for name in ("step", "physics", "control", "mpc"):
        for quantile in ("p50", "p95", "p99", "max"):
            row[f"{name}_{quantile}_us"] = j["timings_us"].get(name, {}).get(quantile)
    for name, duration in j["over_budget_s"].items():
        row["exceeded_s_" + name] = duration
        row["peak_" + name] = j["peak"][name]
    row["ground_geom"] = j.get("ground_contact", {}).get("geom", "")
    row["surface"] = "box" if r.get("sharp") else "hfield"
    row["first_violation_s"] = j.get("first_violation_s")
    row["first_violation"] = j.get("first_violation")
    row["sensor_loss"] = j["loss_fraction"]
    row["seed"] = j["trial"]["seed"]
    row["delay_us"] = j["trial"]["delay_us"]
    row["maneuver"] = j["trial"]["maneuver"]
    row["yaw_target"] = j["trial"]["yaw"]
    for k in (
        "pass",
        "end",
        "duration_s",
        "ball_rms_mm",
        "ball_peak_mm",
        "speed_mae",
        "yaw_mae",
        "stop_mae",
        "max_tilt_deg",
        "attitude_error_rms_deg",
        "saturation_fraction",
        "limited_s",
        "max_slip_mps",
        "replay_sha256",
        "model_sha256",
    ):
        row[k] = j[k]
    for k in (
        "kind",
        "target_mps",
        "grade_deg",
        "amplitude_m",
        "length_m",
        "side",
        "covered",
        "entry_s",
        "clear_s",
        "max_abs_y_m",
        "max_roll_deg",
        "max_clearance_mm",
        "peak_ball_s",
        "local_speed_mae",
        "local_speed_min",
        "local_speed_max",
        "local_yaw_mae",
        "max_speed_mps",
        "local_ball_peak_mm",
        "inside_15_fraction",
        "inside_30_fraction",
        "recovery_15_s",
        "last_second_ball_rms_mm",
        "local_ball_rms_mm",
        "on_target",
        "off_map",
        "entry_mps",
        "start_m",
        "dx_m",
        "dy_m",
        "brake_distance_m",
        "brake_time_s",
        "brake_entry_mps",
        "reverse_yaw_mae",
        "push_peak_mm",
        "push_recovery_s",
    ):
        row[k] = r[k]
    return row


def execute(job):
    args = job[-1]
    folder = Path(args[-1])
    with (folder.parent / (folder.name + ".log")).open("x") as log:
        # Run the original V1/V2 chassis without changing the archived plan.
        res = subprocess.run([*args, "--hardware", "base", "--legacy-sensors"], stdout=log,
                             stderr=subprocess.STDOUT, check=False)
    with (folder / "metrics.json").open() as f:
        j = json.load(f)
    if res.returncode != int(not j["pass"]):
        raise RuntimeError(f"{folder} exit {res.returncode}")
    return summarize(job, j)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bin", default="./build/traybot")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--suite", choices=SUITES, nargs="+", default=["smoke"])
    parser.add_argument("--stabilization", choices=("standard", "adaptive", "recovery"), default="recovery")
    parser.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1))
    opt = parser.parse_args()
    if not new_run_target(opt.out):
        parser.error("输出必须位于 run/ 下")
    tasks = []
    for suite in opt.suite:
        for c in SUITES[suite]():
            for version, ctrl in VERSIONS.items():
                target = opt.out / suite / version / c.key
                cmd = [
                    opt.bin,
                    "road",
                    "--headless",
                    "--controller",
                    ctrl,
                    "--stabilization",
                    opt.stabilization,
                    *c.flags(),
                    "--out",
                    str(target),
                ]
                tasks.append((suite, c.key, version, cmd))
    if len({cmd[-1] for *_, cmd in tasks}) != len(tasks):
        parser.error("重复工况")
    if opt.jobs <= 0:
        parser.error("并发数须为正整数")
    opt.out.mkdir(parents=True, exist_ok=False)
    for suite in opt.suite:
        for version in VERSIONS:
            (opt.out / suite / version).mkdir(parents=True)
    with (opt.out / "plan.json").open("x") as plan:
        json.dump(tasks, plan, indent=2)
    with ThreadPoolExecutor(opt.jobs) as pool:
        futures = [pool.submit(execute, t) for t in tasks]
        rows = []
        for job, result in zip(tasks, futures):
            try:
                rows.append(result.result())
            except (OSError, RuntimeError, ValueError, LookupError, TypeError, ArithmeticError) as e:
                print("ERROR", job[-1][-1], repr(e), flush=True)
    if rows:
        with (opt.out / "summary.csv").open("x", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    for suite, version in itertools.product(opt.suite, VERSIONS):
        trials = [r for r in rows if r["suite"] == suite and r["version"] == version]
        print(suite, version, sum(r["pass"] for r in trials), "/", len(trials))
    if len(rows) != len(tasks):
        return 2
    for a, b in zip(rows[::2], rows[1::2]):
        if a["case"] != b["case"] or a["model_sha256"] != b["model_sha256"]:
            raise ValueError("两版使用的工况或实体模型不一致")
    # 极限探索允许物理失败，错误、缺失或不可用的记录始终返回非零。
    return int(any(not r["pass"] and r["suite"] not in EXPLORATORY for r in rows))


if __name__ == "__main__":
    raise SystemExit(main())
