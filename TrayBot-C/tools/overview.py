#!/usr/bin/env python3
"""从已测批次生成本地验收网页，直接用浏览器打开。依赖 markdown-it-py。"""

import json
import os
import re
from html import escape
from pathlib import Path

from center_lookup import render as render_center
from markdown_it import MarkdownIt

ROOT = Path(__file__).resolve().parent.parent
RUN = ROOT / "run"
TEST = RUN / "validated"
ROAD = RUN / "terrain/release"
PHASE = RUN / "terrain/phase"
HOME = TEST / "index.html"
RECOVERY = TEST / "recovery"
LATEST = RUN / "terrain/delivery"
EXTRA = RUN / "terrain/delivery-phase"
UPDATED = (RECOVERY / "report.md").is_file()
MEDIA = (LATEST if UPDATED else ROAD) / "media"
PAGES = {
    ROOT / "docs/Validation.md": HOME,
    **{
        base / "report.md": base / "report.html"
        for base in (
            TEST / "v1",
            TEST / "v2",
            TEST / "bench",
            TEST / "contact",
            TEST / "display/memory",
            ROAD,
            PHASE,
        )
    },
    ROAD / "limits.md": ROAD / "limits.html",
}
NAV = [
    ("总览", HOME),
    ("V1", TEST / "v1/report.html"),
    ("V2", TEST / "v2/report.html"),
    ("路测", ROAD / "report.html"),
    ("极限", ROAD / "limits.html"),
    ("冲击", TEST / "contact/report.html"),
    ("实时率", TEST / "bench/report.html"),
    ("内存", TEST / "display/memory/report.html"),
    ("交互曲线", ROAD / "index.html"),
]
if UPDATED:
    for folder in (
        RECOVERY,
        LATEST,
        EXTRA,
        RUN / "terrain/transfer-old",
        RUN / "terrain/transfer-new",
        TEST / "bench-recovery",
        TEST / "contact-delivery",
        TEST / "delivery-v1",
        TEST / "delivery-v2",
        TEST / "display-recovery/memory",
        TEST / "endurance",
        TEST / "round-trip",
        TEST / "moving/memory",
    ):
        PAGES[folder / "report.md"] = folder / "report.html"
    PAGES[LATEST / "limits.md"] = LATEST / "limits.html"
    NAV[1:] = [
        ("V1", TEST / "delivery-v1/report.html"),
        ("V2", TEST / "delivery-v2/report.html"),
        ("恢复控制", RECOVERY / "report.html"),
        ("路测", LATEST / "report.html"),
        ("极限", LATEST / "limits.html"),
        ("冲击", TEST / "contact-delivery/report.html"),
        ("实时率", TEST / "bench-recovery/report.html"),
        ("连续驾驶", TEST / "endurance/report.html"),
        ("内存", TEST / "display-recovery/memory/report.html"),
        ("交互曲线", LATEST / "index.html"),
    ]


def link(base, file):
    return escape(os.path.relpath(file, base.parent), quote=True)


def player(base, title, label, preview, movie, duration, chapters):
    items = []
    prev = -1
    for t, name in chapters:
        if not prev < t < duration or t < 0:
            raise ValueError("视频章节时间不符")
        prev = t
        minutes, seconds = divmod(int(t), 60)
        items.append(
            f'<button data-time="{t:.5f}"><span>{minutes:02d}:{seconds:02d}</span>{escape(name)}</button>'
        )
    return f'''<div class="cinema">
    <video controls playsinline preload="metadata" aria-label="{title}" poster="{link(base, preview)}" src="{link(base, movie)}"></video>
    <div class="chapters"><b>{label} <small>{duration:g} 秒　·　30 FPS</small></b>{"".join(items)}</div></div>'''


def driving_player(base):
    folder = base.parent
    record = json.loads((folder / "summary.json").read_text())
    if folder.name == "endurance":
        key = "v2-drive"
        title = "V2 连续驾驶"
        times = record["v2"]["change_s"]
        if len(times) != 32:
            raise ValueError("连续驾驶记录不完整")
        chapters = [
            (0, "起步"),
            (times[1], "左转绕圈"),
            (times[3], "右转绕圈"),
            (times[5], "停车"),
            (times[6], "倒车与左转"),
            (times[9], "倒车与右转"),
            (times[12], "前进连续变向"),
            (times[26], "倒车连续变向"),
            (times[31], "停车稳球"),
        ]
        other = ("坡道往返实录", TEST / "round-trip/report.html")
    else:
        key = "v2-return"
        title = "V2 颠簸往返"
        run = record["route"]["v2"]
        times = run["change_s"]
        chapters = [
            (0, "起步"),
            (run["outbound"]["enter_s"], "前进过障"),
            (times[1], "坡后停车"),
            (times[2], "倒车起步"),
            (run["inbound"]["enter_s"], "倒车过障"),
            (times[3], "返回停车"),
        ]
        other = ("两分钟驾驶实录", TEST / "endurance/report.html")
    video = json.loads((folder / key / "video.json").read_text())["streams"][0]
    duration = int(video["nb_frames"]) / 30
    if video["avg_frame_rate"] != "30/1" or duration != (120 if key == "v2-drive" else 30):
        raise ValueError(f"{key} 视频时长或帧率不符")
    page = player(
        base, title, title, folder / key / "middle.png", folder / (key + ".mp4"), duration, chapters
    )
    return page + f'<div class="quick"><a href="{link(base, other[1])}">{other[0]}</a></div>'


def cinema(recovery=False):
    base = RECOVERY / "report.html" if recovery else HOME
    media = RECOVERY / "media" if recovery else MEDIA
    receipt = json.loads((media / "receipt.json").read_text())
    time = 0
    chapters = []
    for shot in receipt["shots"]:
        chapters.append((time / 30, shot["title"]))
        time += int(shot["video"]["nb_frames"])
    if time != int(receipt["video"]["nb_frames"]) or receipt["video"]["avg_frame_rate"] != "30/1":
        raise ValueError("视频时间线不一致")
    title = "V2 恢复控制前后" if recovery else "V1 与 V2 同场仿真实录"
    preview = "bank/preview.png" if recovery else "slalom/preview.png"
    label = "恢复对照" if recovery else "同场实录"
    page = player(base, title, label, media / preview, media / "TrayBot.mp4", time / 30, chapters)
    if recovery:
        return page
    buttons = [
        ("查看逐局曲线", ROAD / "index.html"),
        ("左轮凸台位置对照", PHASE / "index.html"),
        ("打开对照视频", MEDIA / "TrayBot.mp4"),
        ("查看冲击分析", TEST / "contact/report.html"),
    ]
    if UPDATED:
        buttons = [
            ("冲击恢复前后实录", RECOVERY / "report.html"),
            ("坡道往返与停车", TEST / "round-trip/report.html"),
            ("球距与车速", TEST / "center.html"),
            ("查看逐局曲线", LATEST / "index.html"),
            ("凸台位置对照", EXTRA / "index.html"),
            ("新尺寸与速度", RUN / "terrain/transfer-new/index.html"),
        ]
    return (
        page
        + '<div class="quick">'
        + "".join(f'<a href="{link(HOME, ref)}">{label}</a>' for label, ref in buttons)
        + "</div>"
    )


def render(source, target, template):
    # 首次生成时，目标 HTML 可能排在总览之后。检查它的源文件，避免依赖旧网页。
    inputs = {page: doc for doc, page in PAGES.items()}

    def adjust(match):
        href = match[2]
        if href.startswith(("https://", "http://", "#")):
            return match[0]
        file, _, anchor = href.partition("#")
        path = (source.parent / file).resolve()
        if not path.is_relative_to(ROOT) or not inputs.get(path, path).is_file():
            raise ValueError(f"页面引用缺失 {source} {path}")
        suffix = "#" + anchor if anchor else ""
        return f'{match[1]}="{link(target, PAGES.get(path, path))}{suffix}"'

    markdown = source.read_text()
    if source == ROOT / "docs/Validation.md":
        # The repository links to restore instructions. Local pages open the restored files.
        markdown = re.sub(r'\]\(Restore\.md#验收报告与样本 "(run/[^"]+)"\)', r'](../\1)', markdown)
    text = MarkdownIt("commonmark", {"html": False}).enable("table").render(markdown)
    text = re.sub(r'(href|src)="([^"]+)"', adjust, text)
    title, body = text.split("</h1>", 1)
    if not title.startswith("<h1>"):
        raise ValueError(f"标题缺失 {source}")
    body = body.replace("<table>", '<div class="scroll" tabindex="0"><table>').replace(
        "</table>", "</table></div>"
    )
    toc = []

    def heading(m):
        label = m[1]
        anchor = "s" + str(len(toc) + 1)
        toc.append(f'<a href="#{anchor}">{label}</a>')
        return f'<h2 id="{anchor}">{label}</h2>'

    body = re.sub(r"<h2>(.*?)</h2>", heading, body)
    intro = ""
    recovery = target == RECOVERY / "report.html"
    driving = target.parent in (TEST / "endurance", TEST / "round-trip")
    if target == HOME or recovery or driving:
        intro, body = body.split("</p>", 1)
        intro += "</p>"
    nav = "".join(f'<a href="{link(target, ref)}">{label}</a>' for label, ref in NAV)
    keys = {
        "TITLE": title[4:],
        "BODY": body,
        "TOC": "".join(toc),
        "HOME": link(target, HOME),
        "NAV": nav,
        "LEAD": intro,
        "CINEMA": driving_player(target)
        if driving
        else cinema(recovery)
        if target == HOME or recovery
        else "",
    }
    result = re.sub(r"@([A-Z]+)@", lambda match: keys[match[1]], template)
    target.write_text(result)


def main():
    template = Path(__file__).with_suffix(".html").read_text()
    if UPDATED:
        render_center(LATEST, TEST / "center.html")
    for source, target in PAGES.items():
        render(source, target, template)
    print(f"{len(PAGES)} pages", HOME)


if __name__ == "__main__":
    main()
