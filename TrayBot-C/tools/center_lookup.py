"""将已核对的实测点分组。只做离线查看，不参与行驶、估计、控制或计分。"""

import csv
import json
import math
import os
import re
import shlex
from html import escape
from pathlib import Path

SIDES = {"both": "双轮", "left": "左轮", "right": "右轮"}
GROUPS = {
    "approach": (
        "单轮速度扫描",
        "每格每版 12 局。左右轮分别测默认位置、提前 90 mm 和推后 130 mm，含 1 ms 与 0.5 ms 两种步长。两处偏移还叠加初态及传感扰动。",
    ),
    "routes": (
        "坡道连续颠簸",
        "每格每版 1 局。上坡、下坡叠加凸台、横槽、左右坑和起伏路。0.8 m/s 路段长 4 m，其他速度 6 m。",
    ),
    "slope": ("上坡和下坡", "每格每版 1 局。长 3.6 m，在坡道首尾各用 0.6 m 过渡坡度。标注恒坡段角度。"),
    "wave": ("起伏路", "每格每版 1 局。正弦形起伏，幅值为偏离基准面的单边高度，波长 1 或 2 m。"),
    "step": ("凸台", "每格每版 1 局。高出路面的凸台沿行驶方向长 240 mm，高度场采用 10 mm 过渡边。"),
    "groove": ("凹槽", "每格每版 1 局。标注行驶方向的槽宽及槽深。窄槽两边可能同时支撑车轮。"),
    "pit": ("凹坑", "每格每版 1 局。标注纵向长度和中心深度，实际接触还受轮宽、轨迹和网格影响。"),
    "rough": (
        "平路连续颠簸",
        "每格每版 1 局。先后驶过凸台、横槽、左坑、右坑和起伏。0.6 m/s 用 4 m，其余用 6 m。",
    ),
}
ISSUES = {
    "fallen": "触地",
    "rim": "碰框",
    "tilt": "倾角超限",
    "missed": "未按规定过障",
    "speed_mae": "速度超限",
    "yaw_mae": "偏航超限",
    "ball_rms_mm": "球距 RMS 超限",
    "ball_peak_mm": "球距峰值超限",
}


def category(r):
    name = r["suite"]
    kind = r["kind"]
    side = SIDES[r["side"]]
    grade = float(r["grade_deg"])
    length = round(1000 * float(r["length_m"]))
    size = round(1000 * float(r["amplitude_m"]))
    if name == "approach":
        shape = {"step": "凸台", "groove": "凹槽", "pit": "凹坑"}[kind]
        edge = "圆滑坑" if kind == "pit" else ("直角边" if r["surface"] == "box" else "过渡边")
        return name, f"{shape} {size} mm", f"{edge} · {length} mm"
    if name == "routes":
        return name, f"上下坡 {grade:g}°", f"幅值 {size} mm"
    if kind in ("uphill", "downhill"):
        return "slope", "上坡" if kind == "uphill" else "下坡", f"{grade:g}°"
    if kind == "wave":
        return kind, f"波长 {length / 1000:g} m", f"幅值 {size} mm"
    if kind == "step":
        return kind, side, f"高 {size} mm"
    if kind == "rough":
        return kind, "连续颠簸", f"幅值 {size} mm"
    return kind, f"{side} · {length} mm", f"深 {size} mm"


def group_data(csv_file):
    groups = {k: {"name": n, "note": note, "rows": {}, "speeds": []} for k, (n, note) in GROUPS.items()}
    keys = set()
    with csv_file.open() as f:
        for r in csv.DictReader(f):
            if r["suite"] not in ("approach", "routes", "limits") or r["kind"] == "flat":
                continue
            group, hint, label = category(r)
            g = groups[group]
            slot = g["rows"].setdefault((hint, label), {"hint": hint, "label": label, "cells": {}})
            speed = f"{float(r['target_mps']):g}"
            if speed not in g["speeds"]:
                g["speeds"].append(speed)
            cell = slot["cells"].setdefault(speed, {"v1": [], "v2": []})
            v = r["version"]
            slug = r["suite"] + "/" + r["case"]
            if (slug, v) in keys or not re.fullmatch("[a-z0-9./-]+", slug):
                raise ValueError(f"无效或重复的工况 {slug} {v}")
            keys.add((slug, v))
            issues = [ISSUES[t] for t in r["issues"].split("|") if t]
            if r["pass"] != str(not issues):
                raise ValueError(f"判定不符 {slug}")
            args = shlex.split(r["cmd"])
            dt = float(args[args.index("--dt-ms") + 1]) if "--dt-ms" in args else 1
            values = [
                float(r[k])
                for k in (
                    "ball_peak_mm",
                    "local_ball_rms_mm",
                    "entry_mps",
                    "speed_mae",
                    "wheel_unload_ms",
                    "local_ball_peak_mm",
                    "peak_ball_s",
                )
            ]
            if not all(map(math.isfinite, values)):
                raise ValueError(slug)
            shift = round(1000 * (float(r["start_m"]) - 2 * float(speed)))
            cell[v].append(
                [slug, "、".join(issues), SIDES[r["side"]], int(float(r["seed"])), dt, *values, shift]
            )
    for name, g in groups.items():
        g["speeds"].sort(key=float)
        rows = list(g["rows"].values())
        if not rows:
            raise ValueError(f"缺少测试 {name}")
        hints = list(dict.fromkeys(r["hint"] for r in rows))
        rows.sort(key=lambda r: hints.index(r["hint"]))
        g["rows"] = rows
        for row in rows:
            for speed in g["speeds"]:
                cell = row["cells"][speed]
                if len(cell["v1"]) != (12 if name == "approach" else 1) or [c[0] for c in cell["v1"]] != [
                    c[0] for c in cell["v2"]
                ]:
                    raise ValueError(f"{name} 没有完整配对 {speed}")
    matching = groups["approach"]
    speed = matching["speeds"][0]
    peaks = {
        (round(entry[5], 1), entry[3], round(1000 * entry[11], 2))
        for row in matching["rows"]
        for cases in row["cells"][speed].values()
        for entry in [max(cases, key=lambda item: item[5])]
    }
    if len(peaks) == 1:
        height, seed, ms = peaks.pop()
        if ms < 50:
            matching["tip"] = (
                f"{speed} m/s 列的 {height} mm 均来自种子 {seed} 的第 {ms:g} ms，此时尚未接触障碍。"
                "切到“只看过障”可分辨实际冲击。"
            )
    return groups, len(keys)


def render(root, target):
    data, count = group_data(root / "summary.csv")
    template = Path(__file__).with_suffix(".html").read_text()
    database = json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False).replace(
        "<", r"\u003c"
    )
    link = escape(Path(os.path.relpath(root / "index.html", target.parent)).as_posix(), quote=True)
    target.write_text(
        template.replace("@DATA@", database).replace("@COUNT@", f"{count:,}").replace("@ROAD@", link)
    )
