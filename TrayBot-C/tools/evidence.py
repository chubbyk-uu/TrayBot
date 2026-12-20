#!/usr/bin/env python3
"""打包本机发布批次的说明、分数、复验回执、视频与指定回放。"""

import argparse
import hashlib
import json
import subprocess
import zipfile
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit

from road_repeat import digest, read, same_file, same_plan

BASE = Path(__file__).resolve().parent.parent
TEST = BASE / "run/validated"
ROAD = BASE / "run/terrain/release"
EXTRA = BASE / "run/terrain/phase"
MEDIA = ROAD / "media"
RECOVERY = TEST / "recovery"
LATEST = ROAD.with_name("delivery")
PHASE = ROAD.with_name("delivery-phase")


class Links(HTMLParser):
    def __init__(self):
        super().__init__()
        self.paths = []

    def handle_starttag(self, tag, attrs):
        for k, value in attrs:
            if k in ("href", "src", "poster") and value:
                url = urlsplit(value)
                if not url.scheme and url.path:
                    self.paths.append(unquote(url.path))


def examples(updated):
    """精简包中的完整原生输入和判定，成功与失败都要复验。"""
    for root in (ROAD, LATEST) if updated else (ROAD,):
        for version in ("v1", "v2"):
            yield root / "routes" / version / "route-10-both-v1.2-l6-g8"
            yield root / "sharp" / version / "step-10-left-v3"
    if not updated:
        return
    for root in (EXTRA, PHASE):
        yield root / "phase/v2/step-10-left-v2.2-l0.24-grid-0-x-600"
    for root in (ROAD, LATEST):
        yield root / "approach/v2/step-10-right-v2.2-l0.24-grid-0-dt1"
        for version in ("v1", "v2"):
            yield root / "limits" / version / "pit-40-left-v3-l0.24"
    for version in ("v1", "v2"):
        for case in (
            "uphill-12-both-v1.2",
            "downhill-12-both-v1.2",
            "wave-30-both-v1.2",
            "step-10-left-v1.2",
            "groove-10-both-v1.2-l0.22",
            "pit-20-right-v1.2",
            "rough-10-both-v1.2-l6",
        ):
            yield LATEST / "nominal" / version / case
        for action in ("brake", "slalom-l", "slalom-r"):
            yield LATEST / "maneuvers" / version / f"flat-0-both-v3-{action}"


def drive_examples():
    for version in ("v1", "v2"):
        yield TEST / "endurance" / version
        for kind in ("uphill", "downhill", "route"):
            yield TEST / "round-trip" / kind / version


def verify_examples(dest, binary, *, driving=False):
    if not dest.is_relative_to(BASE / "run") or dest.exists():
        raise ValueError("请为复验指定 run/ 下尚不存在的目录")
    dest.mkdir(parents=True)
    results = []
    for sample in drive_examples() if driving else examples(True):
        case = sample.relative_to(TEST if driving else BASE / "run/terrain")
        target = dest / case
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.with_name(target.name + ".log").open("x") as log:
            subprocess.run(
                [binary, "replay", "--headless", "--verify", "--run", sample, "--out", target],
                cwd=BASE,
                stdout=log,
                stderr=subprocess.STDOUT,
                check=True,
            )
        proof = read(target / "replay.json")
        if not proof["pass"] or proof["first_difference"] is not None:
            raise ValueError(f"原生复验失败 {case}")
        rerun = target / "rerun"
        for name in ("model.xml", "replay.bin", "events.csv", "inputs.csv"):
            same_file(sample / name, rerun / name)
        cycles = same_plan(sample / "mpc.csv", rerun / "mpc.csv")
        old, new = read(sample / "metrics.json"), read(rerun / "metrics.json")
        for field in (
            "pass",
            "end",
            "road",
            "ball_rms_mm",
            "ball_peak_mm",
            "speed_mae",
            "yaw_mae",
            "stop_mae",
        ):
            if field == "road" and driving and "road" not in old and "road" not in new:
                continue
            if old[field] != new[field]:
                raise ValueError(f"{case} 指标 {field} 不同")
        if digest(sample / "replay.bin") != old["replay_sha256"]:
            raise ValueError(f"{case} 回放摘要不同")
        results.append(
            {"case": str(case), "pass": old["pass"], "frames": proof["frames"], "mpc_cycles": cycles}
        )
    (dest / "matches.json").write_text(json.dumps(results, indent=2) + "\n")
    print(f"原生复验 {len(results)} 局逐帧一致，其中原任务未通过 {sum(not r['pass'] for r in results)} 局")


def collect():
    files = set()

    def add(folder, *patterns):
        for pattern in patterns:
            hits = {f for f in folder.glob(pattern) if f.is_file()}
            if not hits:
                raise FileNotFoundError(folder / pattern)
            files.update(hits)

    add(
        TEST,
        "index.html",
        "v[12]/report.*",
        "v2/pair.png",
        "contact/*.csv",
        "contact/*.png",
        "contact/report.*",
        "bench/report.*",
        "bench/timings.csv",
        "bench/summary.json",
        "bench/*/bench.json",
        "bench/logs/exit-codes.txt",
        "bench/logs/commands.sh",
        "device/samples.csv",
        "display/memory/report.*",
        "display/memory/memory.png",
        "display/memory/summary.json",
        "display/sizes.json",
        "display/replay-device.csv",
        "display/replay/graphics.json",
        "display/replay/display.csv",
        "display/replay/replay.json",
        "clock/graphics.json",
        "clock/metrics.json",
        "clock-verify/replay.json",
        "soak/graphics.json",
        "soak/inputs.csv",
        "soak/display.csv",
        "soak/metrics.json",
        "soak-verify/replay.json",
        "v2/deadline/metrics.json",
        "v2/deadline-verify/replay.json",
        "v[12]/tests/sweep/sweep.json",
        "v[12]/tests/logs/commands.sh",
        "v[12]/tests/logs/exit-codes.txt",
        "v[12]/tests/*/summary.json",
        "v[12]/tests/compare/compare.json",
        "v2/tests/*/*/prediction.json",
        "v1/tests/M0/metrics.json",
        "v1/tests/M1/*/curves.png",
        "v1/tests/M2/*/curves.png",
        "v1/tests/M3/*/curves.png",
        "v2/tests/mpc-*/nominal/curves.png",
    )
    add(BASE / "run/release", "frozen.sha256", "frozen/tools/roads.py", "logs/preflight.log")
    batches = [(ROAD, "road-replay"), (EXTRA, "phase-replay")]
    updated = (RECOVERY / "report.md").is_file()
    if updated:
        for root in (LATEST, PHASE, ROAD.with_name("transfer-old"), ROAD.with_name("transfer-new")):
            batches.append((root, root.name + "-replay"))
        add(LATEST, "limits.md", "limits.html", "*.png")
        add(BASE / "run/setup", "baseline.sha256")
        add(BASE / "run/release", "preflight/**/*", "h780/**/*")
        add(
            RECOVERY,
            "report.*",
            "changes.csv",
            "summary.json",
            "recovery.png",
            "frozen.sha256",
            "media/TrayBot.mp4",
            "media/receipt.json",
            "media/bank/preview.png",
        )
        add(
            TEST / "bench-recovery",
            "report.*",
            "timings.csv",
            "summary.json",
            "*/bench.json",
            "logs/exit-codes.txt",
            "logs/commands.sh",
            "*/gui/[0-4]/graphics.json",
            "*/gui/[0-4]/display.csv",
            "*-v2/gui/[0-4]/mpc.csv",
        )
        for test, sample in (
            ("flat", TEST / "delivery-v2/tests/mpc-turn/nominal"),
            ("route", LATEST / "routes/v2/route-10-both-v1.2-l6-g8"),
            ("pit", LATEST / "limits/v2/pit-40-left-v3-l0.24"),
        ):
            add(sample, "mpc.csv")
            for attempt in range(5):
                trial = TEST / f"bench-recovery/{test}-v2/gui/{attempt}"
                if same_plan(trial / "mpc.csv", sample / "mpc.csv") != 1600:
                    raise ValueError(f"{trial} 实时预测周期不完整")
        add(
            BASE / "run/course",
            "original/**/*",
            "delivery.sha256",
            "preregistered/**/*",
            "transfer-plan.json",
            "delivery/*.py",
            "delivery/ui-mpc",
            "delivery/*.sh",
            "logs/preflight.log",
            "logs/final-preflight.log",
            "logs/receipt-update.diff",
            "logs/delivery*-tests.log",
            "logs/retest-*-tests.log",
            "logs/checked-*.log",
            "sanitize-final/tests.log",
            "sanitize-final/*/metrics.json",
            "sanitize-final/*-verified/replay.json",
        )
        add(TEST / "contact-delivery", "report.*", "*.csv", "*.png")
        add(
            TEST,
            "delivery-v[12]/report.*",
            "delivery-v[12]/matches.csv",
            "delivery-v[12]/comparison.json",
            "delivery-v[12]/tests/logs/commands.sh",
            "delivery-v[12]/tests/logs/exit-codes.txt",
            "delivery-v[12]/tests/sweep/sweep.json",
            "delivery-v[12]/tests/**/metrics.json",
            "delivery-v[12]/tests/*/summary.json",
            "delivery-v[12]/tests/compare/compare.json",
            "delivery-v1/tests/M[123]/*/curves.png",
            "delivery-v2/pair.png",
            "delivery-v2/tests/*/*/prediction.json",
            "delivery-v2/tests/mpc-*/nominal/curves.png",
            "delivery-v2/deadline/metrics.json",
            "delivery-v2/deadline-verify/replay.json",
            "clock-recovery*/graphics.json",
            "clock-recovery*/metrics.json",
            "clock-recovery*/display.csv",
            "clock-recovery*/mpc.csv",
            "clock-recovery*-verify/replay.json",
            "display-recovery/memory/report.*",
            "display-recovery/memory/memory.png",
            "display-recovery/memory/summary.json",
            "display-recovery/sizes.json",
            "display-recovery/*-device.csv",
            "display-recovery/*/graphics.json",
            "display-recovery/*/display.csv",
            "display-recovery/live/inputs.csv",
            "display-recovery/live/metrics.json",
            "display-recovery/live-verify/replay.json",
            "display-recovery/replay/replay.json",
            "manual-recovery/summary.json",
            "manual-recovery/**/graphics.json",
            "manual-recovery/**/inputs.csv",
            "manual-recovery/verify-*/replay.json",
            "manual-recovery/drive-v[12]/view-*.png",
            "center.html",
            "final-samples/matches.json",
            "drive-samples/matches.json",
            "forecast/summary.json",
            "forecast/cycles.csv",
            "forecast/guard.csv",
            "endurance/report.*",
            "endurance/motion.csv",
            "endurance/motion.png",
            "endurance/summary.json",
            "endurance/v[12]-device.csv",
            "endurance/v[12]/inputs.csv",
            "endurance/v[12]/graphics.json",
            "endurance/v[12]/metrics.json",
            "endurance/v[12]/display.csv",
            "endurance/v[12]-verify/replay.json",
            "endurance/v2-drive.mp4",
            "endurance/v2-drive/video.json",
            "endurance/v2-drive/*.png",
            "moving/memory/report.*",
            "moving/memory/summary.json",
            "moving/memory/memory.png",
            "moving/sizes.json",
            "moving/replay/graphics.json",
            "moving/replay/replay.json",
            "moving/replay/display.csv",
            "moving/replay-device.csv",
            "round-trip/report.*",
            "round-trip/summary.json",
            "round-trip/travel.csv",
            "round-trip/travel.png",
            "round-trip/*/v[12]-device.csv",
            "round-trip/*/v[12]/graphics.json",
            "round-trip/*/v[12]/display.csv",
            "round-trip/*/v[12]-verify/replay.json",
            "round-trip/v2-return.mp4",
            "round-trip/v2-return/video.json",
            "round-trip/v2-return/*.png",
        )
        for root, old in ((ROAD, "road-replay"), (EXTRA, "phase-replay")):
            rerun = TEST / ("legacy-" + root.name)
            original = read(TEST / old / "summary.json")
            verified = read(rerun / "summary.json")
            for key in ("trials", "identical", "samples", "matched_failures", "mpc_cycles", "plan_sha256"):
                if original[key] != verified[key]:
                    raise ValueError(f"{root.name} 原控制复验不符 {key}")
            add(rerun, "matches.csv", "summary.json")
    for root, job in batches:
        add(
            root,
            "index.html",
            "plan.json",
            "verification.json",
            "summary.csv",
            "common.csv",
            "report.md",
            "report.html",
        )
        info = json.loads((root / "verification.json").read_text())
        proof = json.loads((TEST / job / "summary.json").read_text())
        plan = json.loads((root / "plan.json").read_text())
        if not (
            len(plan) == proof["trials"] == proof["identical"] == info["runs"]
            and proof["samples"] == info["samples"]
        ):
            raise ValueError(f"{root} 复验未完成")
        if proof["plan_sha256"] != hashlib.sha256((root / "plan.json").read_bytes()).hexdigest():
            raise ValueError(f"{root} 计划摘要不符")
        if root.name.startswith("transfer-"):
            frozen = json.loads((BASE / "run/course/transfer-plan.json").read_text())
            if [[case, args[7:-2]] for _, case, version, args in plan if version == "v1"] != frozen:
                raise ValueError(f"{root} 与预先固定的试验条件不符")
        add(TEST / job, "matches.csv", "summary.json")
        for group, case, version, args in plan:
            folder = root / group / version / case
            score = json.loads((folder / "metrics.json").read_bytes())
            if score["trial"]["stabilization"] != args[args.index("--stabilization") + 1]:
                raise ValueError(f"{folder} 控制方式不符")
            add(folder, "metrics.json")
    add(ROAD, "limits.md", "limits.html", "*.png")
    add(
        LATEST / "media" if updated else MEDIA,
        "TrayBot.mp4",
        "receipt.json",
        "v[12]-route.mp4",
        "v[12]-route/*.png",
        "v[12]-route/video.json",
        "slalom/preview.png",
        "route/preview.png",
    )
    samples = list(examples(updated))
    if updated:
        samples.extend(drive_examples())
    for folder in samples:
        add(
            folder,
            "metrics.json",
            "manifest.json",
            "model.xml",
            "inputs.csv",
            "events.csv",
            "mpc.csv",
            "replay.bin",
        )
    for page in [path for path in files if path.suffix == ".html"]:
        parser = Links()
        parser.feed(page.read_text())
        for path in parser.paths:
            if (page.parent / path).resolve() not in files:
                raise ValueError(f"{page} 未包含 {path}")
    return sorted(files)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--verify-samples", action="store_true", help="从已解压证据复验路面样例")
    mode.add_argument("--verify-drives", action="store_true", help="复验两分钟驾驶和坡道往返记录")
    p.add_argument("--bin", type=Path, default=BASE / "build/traybot")
    args = p.parse_args()
    dest = args.out.resolve()
    if args.verify_samples or args.verify_drives:
        verify_examples(dest, args.bin.resolve(), driving=args.verify_drives)
        return
    if dest.parent != BASE.parent or dest.suffix != ".zip" or dest.exists():
        p.error("请在项目外层指定未使用的 .zip 文件名")
    files = collect()
    home = (TEST / "index.html").relative_to(BASE.parent).as_posix()
    with zipfile.ZipFile(dest, mode="x", compression=zipfile.ZIP_DEFLATED, compresslevel=5) as out:
        out.writestr(
            "打开报告.html",
            f'<!doctype html><html lang="zh-CN"><meta charset="utf-8">'
            f'<title>TrayBot</title><meta http-equiv="refresh" content="0;url={home}">'
            f'<a href="{home}">打开 TrayBot 验收报告</a></html>',
        )
        for f in files:
            out.write(
                f,
                f.relative_to(BASE.parent).as_posix(),
                compress_type=zipfile.ZIP_STORED if f.suffix in (".mp4", ".png") else zipfile.ZIP_DEFLATED,
            )
    with zipfile.ZipFile(dest) as check:
        bad = check.testzip()
        if bad or len(check.namelist()) != len(files) + 1:
            raise ValueError(f"压缩包校验失败 {bad}")
    print(dest, len(files) + 1, "files", dest.stat().st_size, "bytes")


if __name__ == "__main__":
    main()
