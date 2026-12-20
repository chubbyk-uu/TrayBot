#!/usr/bin/env python3
"""取原生 GPU 回放帧，用 FFmpeg 合成同一工况下的 V1 / V2 对照。"""

import argparse
import csv
import hashlib
import json
import math
import shlex
import subprocess
from pathlib import Path

import numpy as np

# 测试组、工况、字幕、实录时间区间、慢放倍数的分母、相机。
SHOTS = {
    "slalom": (
        "maneuvers",
        "flat-0-both-v3-slalom-l",
        "高速 S 弯",
        "先左转再右转    /    ±0.6 rad/s",
        5.85,
        12.85,
        1,
        1,
    ),
    "up": ("nominal", "uphill-12-both-v1.2", "上坡 12°", "从平路进入坡段，驶过坡顶", 4.85, 9.85, 1, 2),
    "down": ("nominal", "downhill-12-both-v1.2", "下坡 12°", "沿下坡方向前进，驶回平路", 4.85, 9.85, 1, 2),
    "wave": (
        "nominal",
        "wave-30-both-v1.2",
        "连续起伏",
        "振幅 30 mm    /    波长 2 m    /    2 个周期",
        4.9,
        9.4,
        2,
        1,
    ),
    "step": (
        "sharp",
        "step-10-left-v2",
        "单轮撞台",
        "直角凸台    /    高 10 mm    /    只经过左轮",
        5.2,
        5.95,
        8,
        6,
    ),
    "center": (
        "sharp",
        "step-10-left-v2",
        "撞台后的回中",
        "同一局的托盘俯视图    /    参考圆半径 30 mm",
        5.2,
        7.2,
        4,
        4,
    ),
    "groove": (
        "sharp",
        "groove-10-left-v3-l0.22",
        "单轮过槽",
        "槽宽 220 mm    /    深 10 mm    /    只经过左轮",
        5.45,
        6.325,
        8,
        6,
    ),
    "pit": (
        "nominal",
        "pit-20-right-v1.2",
        "右轮过坑",
        "凹坑深 20 mm    /    纵向长 240 mm",
        5.0,
        6.25,
        4,
        6,
    ),
    "brake": (
        "maneuvers",
        "flat-0-both-v3-brake",
        "直线急停",
        "11 s 开始减速    /    上限 2 m/s²",
        10.6,
        15.6,
        1,
        1,
    ),
    "route": (
        "routes",
        "route-10-both-v1.2-l6-g8",
        "坡道连续颠簸",
        "上坡与下坡 8°    /    凸台、凹槽、左右坑和起伏路",
        4.8,
        11.8,
        1,
        1,
    ),
    "edge": (
        "sharp",
        "step-10-left-v3",
        "单轮撞台极限",
        "同一 10 mm 直角凸台    /    车速从 2 提高到 3 m/s",
        5.45,
        6.45,
        8,
        1,
    ),
}
IMPACT = ("approach", "step-10-right-v2.2-l0.24-grid-0-dt1")
POTHOLE = ("limits", "pit-40-left-v3-l0.24")
RECOVERY = {
    "bank": (*IMPACT, "右轮上台", "10 mm 凸台    /    托盘俯视", 5.25, 6.75, 4, 4),
    "heading": (*IMPACT, "冲击后的航向", "同一局    /    观察车轮和路边", 5.25, 12.75, 1, 1),
    "edge": (*IMPACT, "外侧车轮", "路宽 3 m    /    两侧均无护栏", 11.35, 12.10, 8, 6),
    "pit-edge": (*POTHOLE, "左轮过坑", "深 40 mm    /    长 240 mm", 5.45, 6.20, 8, 6),
    "pit-center": (*POTHOLE, "冲击后的球位", "同一局    /    托盘俯视", 5.40, 6.90, 4, 4),
}
COLORS = ("FFA854", "4FE2D0")
FG, MUTED, DIM, ALERT = "F3F8FF", "A9C2D3", "314759", "FF8780"
FPS = 30
HEADER = """[Script Info]
ScriptType: v4.00+
PlayResX: 1920
PlayResY: 1080
ScaledBorderAndShadow: yes
WrapStyle: 2

[V4+ Styles]
Format: Name,Fontname,Fontsize,PrimaryColour,SecondaryColour,OutlineColour,BackColour,Bold,Italic,Underline,StrikeOut,ScaleX,ScaleY,Spacing,Angle,BorderStyle,Outline,Shadow,Alignment,MarginL,MarginR,MarginV,Encoding
Style: text,Noto Sans CJK SC,36,&H00FFFFFF,&H00FFFFFF,&H00000000,&H00000000,0,0,0,0,100,100,0,0,1,0,0,7,0,0,0,1

[Events]
Format: Layer,Start,End,Style,Name,MarginL,MarginR,MarginV,Effect,Text
"""


def timestamp(frame):
    # ASS 精度 10 ms。向下取整保证该字幕已在对应的 30 Hz 帧生效。
    tick = frame * 100 // FPS
    return f"{tick // 360000}:{tick // 6000 % 60:02}:{tick // 100 % 60:02}.{tick % 100:02}"


def rgb(code):
    return "&H" + code[4:] + code[2:4] + code[:2] + "&"


class Caption:
    def __init__(self, total):
        self.lines = [HEADER]
        self.total = total

    def add(self, text, layer, frame):
        a, b = (0, self.total) if frame is None else (frame, frame + 1)
        self.lines.append(f"Dialogue: {layer},{timestamp(a)},{timestamp(b)},text,,0,0,0,,{text}\n")

    def text(self, x, y, value, size, color=FG, right=False, bold=False, frame=None):
        tags = rf"\an{9 if right else 7}\pos({x},{y})\fs{size}\b{int(bold)}\1c{rgb(color)}"
        self.add("{" + tags + "}" + value, 5, frame)

    def shape(self, x, y, commands, color, layer=0, frame=None, alpha=0):
        tags = rf"\pos({int(x)},{int(y)})\p1\1c{rgb(color)}\1a&H{alpha:02X}&"
        self.add("{" + tags + "}" + commands + r"{\p0}", layer, frame)

    def rect(self, x, y, w, h, color, **args):
        self.shape(x, y, f"m 0 0 l {w} 0 {w} {h} 0 {h}", color, **args)

    def dot(self, x, y, rad, color, **args):
        t = round(rad * 0.5523)
        d = rad * 2
        self.shape(
            x - rad,
            y - rad,
            f"m {rad} 0 b {rad + t} 0 {d} {rad - t} {d} {rad} {d} {rad + t} {rad + t} {d} {rad} {d} "
            f"{rad - t} {d} 0 {rad + t} 0 {rad} 0 {rad - t} {rad - t} 0 {rad} 0",
            color,
            **args,
        )


def caption(tracks, shot, index, count, recovery=False):
    _suite, _key, title, description, start, end, slow, _camera = shot
    c = Caption(count)
    goal = tracks[0]["score"]["road"]["target_mps"]
    mode = "原速" if slow == 1 else f"1/{slow} 倍慢放"
    series = "V2 冲击恢复对照" if recovery else "双轮平衡与托盘稳球"
    total = len(RECOVERY if recovery else SHOTS)
    c.rect(28, 23, 7, 88, COLORS[1])
    c.text(
        55,
        10,
        f"TRAYBOT    /    {series}       {index:02}  /  {total:02}",
        34,
        MUTED,
        bold=True,
    )
    c.text(52, 50, title, 63, bold=True)
    c.text(
        1878,
        11,
        f"目标 {goal:g} m/s     ·     {mode}     ·     MuJoCo 4.2.0  仿真实录",
        34,
        MUTED,
        right=True,
    )
    c.text(1878, 64, description, 43, FG, right=True)
    c.rect(28, 130, 1864, 2, DIM)
    top = max(max(r["radius"]) for r in tracks)
    full = next((v for v in (15, 30, 50, 100, 150, 200, 250, 300) if top < v), 350)
    # 图形采用实测数据。曲线按画布像素分桶保留峰值，十字图按同一倍率显示两版局部坐标。
    x0, x1, y0, y1 = 100, 1250, 868, 1010
    c.text(29, 790, "球心到盘心的距离    /    mm", 37, bold=True)
    legend = "橙色为原版    ·    青色为改进版" if recovery else "橙色为 V1    ·    青色为 V2"
    c.text(x1, 792, legend, 32, MUTED, right=True)
    c.text(1330, 790, "整局判定", 37, bold=True)
    c.text(1880, 796, "RMS  /  峰值    mm", 31, MUTED, right=True)
    for v in (0, full / 2, full):
        y = round(y1 - (y1 - y0) * v / full)
        c.rect(x0, y, x1 - x0, 2, DIM)
        c.text(x0 - 14, y - 20, f"{v:g}", 29, MUTED, right=True)
    if full > 100:
        y = round(y1 - (y1 - y0) * 100 / full)
        for x in range(x0, x1, 27):
            c.rect(x, y, 14, 2, ALERT)
        c.text(632, 792, "虚线为 100 mm 峰值门槛", 30, ALERT)
    c.text(x0, 1020, f"{start:.2f} s", 29, MUTED)
    c.text(x1, 1020, f"{end:.2f} s", 29, MUTED, right=True)
    c.rect(1295, 797, 2, 233, DIM)
    for n in range(count):
        x = round(x0 + (x1 - x0) * n / count)
        c.rect(x, y0 - 5, 2, y1 - y0 + 10, FG, layer=1, frame=n)
        c.text(616, 1016, f"{start + n / (FPS * slow):.3f} s", 32, FG, frame=n)
    for i, track in enumerate(tracks):
        score, data = track["score"], track["state"]
        names = ("V2   /   原版", "V2   /   改进版") if recovery else ("V1   /   经典控制", "V2   /   MPC")
        color, name = COLORS[i], names[i]
        left = 28 + i * 940
        c.text(left + 2, 143, name, 42, color, bold=True)
        c.rect(left, 199, 924, 5, color)
        side = left + 818
        c.rect(side - 94, 220, 188, 208, "0C1723", layer=1, alpha=20)
        c.text(side - 82, 223, f"中心 ±{full} mm", 26, MUTED)
        c.rect(side - 72, 338, 146, 2, "507381", layer=2)
        c.rect(side, 266, 2, 146, "507381", layer=2)
        c.text(side + 6, 254, "+X", 22, MUTED)
        c.text(side - 83, 309, "+Y", 22, MUTED)
        c.dot(side, 338, 4, FG, layer=2)
        out = "通过" if score["pass"] else ("碰框" if score["end"] == "rim" else "未通过")
        if recovery and not score["pass"]:
            out = {"fallen": "触地", "tilt": "倾角超限"}.get(score["end"], out)
        line = 854 + i * 65
        c.text(1330, line, ("原", "新")[i] if recovery else "V" + str(i + 1), 43, color, bold=True)
        c.text(1418, line, out, 41, FG if score["pass"] else ALERT, bold=True)
        c.text(1880, line, f"{score['ball_rms_mm']:.2f}  /  {score['ball_peak_mm']:.2f}", 44, right=True)
        # 轨迹在物理终止点截断，不延长失败局的运动。
        crop = (data[:, 0] >= start) & (data[:, 0] <= end)
        ix = np.rint((data[crop, 0] - start) / (end - start) * (x1 - x0)).astype(int)
        at, where = np.unique(ix, return_index=True)
        peak = np.maximum.reduceat(track["radius"][crop], where)
        points = list(zip(at, np.rint((full - peak) / full * (y1 - y0)).astype(int)))
        line = "m 0 0 l " + " ".join(f"{x} {y}" for x, y in points)
        line += " " + " ".join(f"{x} {y + 4}" for x, y in reversed(points)) + " 0 0"
        c.shape(x0, y0, line, color, layer=2, alpha=20)
        for n in range(count):
            j = track["samples"][min(n, len(track["samples"]) - 1)]
            t, offset, v = data[j, 0], track["radius"][j], data[j, 54]
            stopped = n >= len(track["samples"])
            if stopped:
                stop = score["duration_s"] if recovery else t
                caption = f"{stop:.3f} s   记录结束，保留末帧"
            else:
                caption = f"车速  {v:.2f} m/s       球距  {offset:.1f} mm"
                x = round(x0 + (x1 - x0) * (t - start) / (end - start))
                y = round(y1 - (y1 - y0) * offset / full)
                c.dot(x, y, 6, color, layer=4, frame=n)
            c.text(left + 916, 144, caption, 39, ALERT if stopped else FG, right=True, frame=n)
            x = round(side - 72 * data[j, 44] * 1000 / full)
            y = round(338 - 72 * data[j, 43] * 1000 / full)
            c.dot(x, y, 7, color, layer=4, frame=n)
    failed = any(not r["score"]["pass"] for r in tracks)
    note = "碰框即终止，曲线止于末帧" if failed else "按完整 16 秒评测，画面为节选"
    if recovery:
        note = "按原始窗口评分，提前终止计失败"
    c.text(
        1330,
        1012,
        note,
        30,
        ALERT if failed else MUTED,
    )
    return "".join(c.lines)


def run(command, dest):
    args = list(map(str, command))
    with (dest / "commands.log").open("a") as log:
        print(shlex.join(args), file=log, flush=True)
        subprocess.run(args, cwd=dest, check=True, stdout=log, stderr=subprocess.STDOUT)


def info(dest, name, frames):
    run(["ffmpeg", "-nostdin", "-v", "error", "-xerror", "-i", name, "-f", "null", "-"], dest)
    meta = json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=codec_name,width,height,avg_frame_rate,duration,nb_frames",
                "-of",
                "json",
                dest / name,
            ]
        )
    )
    video = meta["streams"][0]
    if (video["width"], video["height"], video["avg_frame_rate"], int(video["nb_frames"])) != (
        1920,
        1080,
        "30/1",
        frames,
    ):
        raise ValueError(f"视频长度或规格不符 {video}")
    video["sha256"] = hashlib.sha256((dest / name).read_bytes()).hexdigest()
    return video


def render(root, dest, gui, label, recovery=None):
    catalog = RECOVERY if recovery else SHOTS
    shot = catalog[label]
    suite, key, title, desc, start, end, slow, camera = shot
    index = list(catalog).index(label) + 1
    dest.mkdir()
    tracks = []
    count = round((end - start) * FPS * slow)
    files = []
    command = ["ffmpeg", "-nostdin", "-loglevel", "error"]
    filters = []
    labels = ("adaptive", "recovery") if recovery else ("v1", "v2")
    for i, v in enumerate(labels):
        src = (root, recovery)[i] / suite / "v2" / key if recovery else root / suite / v / key
        score = json.loads((src / "metrics.json").read_text())
        if recovery:
            trial = score["trial"]
            if trial["controller"] != "mpc" or trial["stabilization"] != v:
                raise ValueError(f"控制配置不符 {src}")
            if tracks and score["model_sha256"] != tracks[0]["score"]["model_sha256"]:
                raise ValueError(f"对照模型不同 {src}")
        stop = min(end, score["duration_s"])
        if stop <= start or not score["valid"] or score["log_drops"]:
            raise ValueError(f"无有效帧 {src}")
        replay = src / "replay.bin"
        if hashlib.sha256(replay.read_bytes()).hexdigest() != score["replay_sha256"]:
            raise ValueError(f"回放校验失败 {src}")
        data = np.memmap(replay, dtype="=f8", offset=8, mode="r").reshape(-1, 71)
        radii = np.linalg.norm(data[:, 43:45], axis=1) * 1000
        if abs(max(radii) - score["ball_peak_mm"]) > 1e-7:
            raise ValueError("实录与球距指标不一致")
        out = dest / v
        render_cmd = [
            gui,
            "replay",
            "--run",
            src,
            "--out",
            out,
            "--camera",
            camera,
            "--fps",
            FPS * slow,
            "--from-s",
            start,
            "--until-s",
            f"{stop:.9f}",
            "--frames",
            out / "frames",
        ]
        # 可执行程序从项目根目录解析设计文件及 run/ 路径。
        with (dest / "commands.log").open("a") as log:
            print(shlex.join(list(map(str, render_cmd))), file=log, flush=True)
            subprocess.run(list(map(str, render_cmd)), stdout=log, stderr=subprocess.STDOUT, check=True)
        with (out / "frame_times.csv").open() as f:
            rows = list(csv.DictReader(f))
        times = np.array([float(r["recorded_s"]) for r in rows])
        samples = np.rint(times / data[0, 0]).astype(int) - 1
        frames = sorted((out / "frames").glob("*.png"))
        if (
            len(frames) != len(rows)
            or len(rows) != math.ceil((stop - start) * FPS * slow - 1e-7)
            or not np.all(np.abs(data[samples, 0] - times) < 1e-8)
            or np.any(np.diff(samples) <= 0)
        ):
            raise ValueError(f"回放时序错误 {src}")
        tracks.append({"score": score, "state": data, "radius": radii, "samples": samples})
        files.extend(frames)
        command += ["-framerate", FPS, "-i", f"{v}/frames/%06d.png"]
        extra = ",pad=940:560:0:0:color=0x0d1722" if not i else ""
        filters.append(
            f"[{i}:v]crop=1024:620:2:106,scale=924:560:flags=lanczos,setsar=1{extra},"
            f"tpad=stop_mode=clone:stop={count - len(rows)}[v{i}]"
        )
    (dest / "labels.ass").write_text(caption(tracks, shot, index, count, recovery is not None))
    filters.append(
        "[v0][v1]hstack=inputs=2,pad=1920:1080:28:204:color=0x0d1722,ass=labels.ass,format=yuv420p[movie]"
    )
    run(
        command
        + [
            "-filter_complex_threads",
            "4",
            "-filter_complex",
            ";".join(filters),
            "-map",
            "[movie]",
            "-c:v",
            "libx264",
            "-crf",
            "16",
            "-preset",
            "medium",
            "-threads",
            "6",
            "-movflags",
            "+faststart",
            "segment.mp4",
        ],
        dest,
    )
    video = info(dest, "segment.mp4", count)
    for name, n in (("opening", 0), ("preview", count // 2), ("last", count - 1)):
        run(
            [
                "ffmpeg",
                "-nostdin",
                "-v",
                "error",
                "-i",
                "segment.mp4",
                "-vf",
                f"select=eq(n\\,{n})",
                "-frames:v",
                1,
                f"{name}.png",
            ],
            dest,
        )
    meta = {
        "shot": label,
        "suite": suite,
        "case": key,
        "title": title,
        "detail": desc,
        "first_s": start,
        "end_s": end,
        "playback": 1 / slow,
        "camera": camera,
        "video": video,
        "source": [t["score"]["replay_sha256"] for t in tracks],
    }
    (dest / "receipt.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n")
    # 只有成功编码且完整解码后，才移除本次新建的临时 PNG。
    for p in files:
        p.unlink()
    for v in labels:
        (dest / v / "frames").rmdir()
    return meta


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--gui", type=Path, default=Path("build-ui/traybot"))
    p.add_argument("--recovery", type=Path, help="与原 V2 配对的恢复控制路测目录")
    p.add_argument("--shots", nargs="+")
    args = p.parse_args()
    group = RECOVERY if args.recovery else SHOTS
    args.shots = args.shots or list(group)
    if not all(label in group for label in args.shots):
        p.error("片段应选自 " + ", ".join(group))
    root, dest = args.root.resolve(), args.out.resolve()
    if not dest.is_relative_to(Path("run").resolve()) or len(set(args.shots)) != len(args.shots):
        p.error("请使用 run/ 下的新目录，每个片段只选一次")
    dest.mkdir(parents=True, exist_ok=False)
    shots = []
    for label in args.shots:
        shots.append(render(root, dest / label, args.gui.resolve(), label, args.recovery))
        print(label, shots[-1]["video"]["nb_frames"], flush=True)
    (dest / "concat.txt").write_text("".join(f"file '{k}/segment.mp4'\n" for k in args.shots))
    run(
        [
            "ffmpeg",
            "-nostdin",
            "-v",
            "error",
            "-f",
            "concat",
            "-safe",
            "1",
            "-i",
            "concat.txt",
            "-c",
            "copy",
            "-movflags",
            "+faststart",
            "TrayBot.mp4",
        ],
        dest,
    )
    result = info(dest, "TrayBot.mp4", sum(int(s["video"]["nb_frames"]) for s in shots))
    (dest / "receipt.json").write_text(
        json.dumps({"video": result, "shots": shots}, indent=2, ensure_ascii=False) + "\n"
    )
    print(dest / "TrayBot.mp4", result)


if __name__ == "__main__":
    main()
