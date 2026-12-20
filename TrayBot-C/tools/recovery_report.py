#!/usr/bin/env python3
"""逐局比较恢复控制与原抗冲击控制，检查同一版本前后的模型、指令和评分。"""

import argparse
import csv
import json
import os
import shlex
from collections import Counter
from pathlib import Path
from statistics import mean

import numpy as np
from road_report import GROUPS, REASONS, csv_file, frames, read_rows, require, section, table
from traces import open_trace

EXAMPLES = (
    ("phase", "step-10-left-v2.2-l0.24-grid-0-x-600", "左轮过 10 mm 凸台，2.2 m/s"),
    ("limits", "pit-40-left-v3-l0.24", "左轮过 40 mm 凹坑，3.0 m/s"),
)
LABELS = {"time": "到时", "fallen": "触地", "tilt": "倾角超限", "rim": "碰框", "lost": "落球"}


def check_setup(a, b):
    keys = ("suite", "case", "version", "model_sha256", "seed", "delay_us", "yaw_target", "target_mps")
    require(all(a[k] == b[k] for k in keys), f"工况不同 {a['dir']}")
    commands = []
    trials = []
    for row, mode in ((a, "adaptive"), (b, "recovery")):
        args = shlex.split(row["cmd"])
        i = args.index("--stabilization")
        require(args[i + 1] == mode and args[-2] == "--out", row["cmd"])
        commands.append(args[1:i] + args[i + 2 : -2])
        meta = json.loads((row["dir"] / "manifest.json").read_bytes())
        require(meta["trial"].pop("stabilization") == mode, row["dir"])
        trials.append([meta[k] for k in ("config", "boxes", "initial", "library_sha256", "trial")])
    require(commands[0] == commands[1] and trials[0] == trials[1], f"条件不一致 {a['dir']}")


def compare(a, b, batch):
    check_setup(a, b)
    row = {k: a[k] for k in ("suite", "case", "version", "kind", "side", "target_mps", "seed")}
    row["batch"] = batch
    row["unchanged"] = a["replay_sha256"] == b["replay_sha256"]
    states = [frames(a), frames(b)]
    n = min(len(state) for state, _ in states)
    require(np.array_equal(states[0][0][:n, 0], states[1][0][:n, 0]), a["dir"])
    require(np.array_equal(states[0][0][:n, 56:58], states[1][0][:n, 56:58]), a["dir"])
    row["common_s"] = states[0][0][n - 1, 0]
    for prefix, item, (_, radius) in zip(("old_", "new_"), (a, b), states):
        for k in (
            "pass",
            "end",
            "duration_s",
            "issues",
            "off_map",
            "ball_rms_mm",
            "ball_peak_mm",
            "max_abs_y_m",
            "speed_mae",
            "yaw_mae",
            "stop_mae",
            "replay_sha256",
        ):
            row[prefix + k] = item[k]
        row[prefix + "common_rms_mm"] = np.sqrt(np.mean(radius[:n] ** 2))
        row[prefix + "common_peak_mm"] = np.max(radius[:n])
        row[prefix + "common_inside_15"] = float(np.mean(radius[:n] <= 15))
    flags = 0
    with (b["dir"] / "events.csv").open() as f:
        for event in csv.DictReader(f):
            if event["event"] == "recovery_mask":
                flags |= int(event["detail"])
    row.update(
        steering=bool(flags & 1),
        braking=bool(flags & 2),
        roll=bool(flags & 4),
        pitch=bool(flags & 8),
        load=bool(flags & 16),
    )
    return row


def result(rows):
    def total(field):
        return sum(row[field] for row in rows)

    return {
        "cases": len(rows),
        "before": total("old_pass"),
        "after": total("new_pass"),
        "gained": sum(r["new_pass"] and not r["old_pass"] for r in rows),
        "lost": sum(r["old_pass"] and not r["new_pass"] for r in rows),
        "same_replay": total("unchanged"),
        "actions": {k: total(k) for k in ("steering", "braking", "roll", "pitch", "load")},
        "early": {k: sum(r[k + "_end"] != "time" for r in rows) for k in ("old", "new")},
        "off": {k: total(k + "_off_map") for k in ("old", "new")},
        "ends": {k: dict(Counter(r[k + "_end"] for r in rows)) for k in ("old", "new")},
        "paired": {k: mean(r[k] for r in rows) for k in rows[0] if "_common_" in k},
    }


def trace(ax, row, title, color):
    fields = ("end_us", "ball_x", "ball_y", "wheel_L_y", "wheel_R_y")
    with open_trace(row["dir"] / "telemetry.csv") as source:
        keys = source.readline().decode().strip().split(",")
        data = np.loadtxt(source, delimiter=",", usecols=[keys.index(k) for k in fields], unpack=True)
    t, x, y, left, right = data
    t = t * 1.0e-6
    r = np.hypot(x, y) * 1000
    require(abs(r.max() - row["ball_peak_mm"]) < 1.0e-5, row["dir"])
    ax[0].plot(t, r, color=color, label=title, lw=1.8)
    ax[1].plot(t, np.maximum(np.abs(left), np.abs(right)), color=color, lw=1.8)
    for i, signal in enumerate((r, np.maximum(np.abs(left), np.abs(right)))):
        ax[i].scatter(t[-1], signal[-1], color=color, s=20, zorder=5)


def plot(samples, target):
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties

    font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if font.exists():
        plt.rcParams["font.family"] = FontProperties(fname=str(font)).get_name()
    fig, axes = plt.subplots(2, len(samples), figsize=(6 * len(samples), 6.2), squeeze=False)
    for col, (name, a, b) in enumerate(samples):
        ax = axes[:, col]
        start = max(0, a["entry_s"] - 0.3)
        end = min(max(a["duration_s"], b["duration_s"]), a["entry_s"] + 3)
        half = json.loads((a["dir"] / "metrics.json").read_bytes())["road"]["half_width_m"]
        for group, row, color in (("原控制", a, "#cb641d"), ("恢复控制", b, "#007c80")):
            trace(ax, row, group, color)
        for k in range(2):
            ax[k].spines[["top", "right"]].set_visible(False)
            ax[k].grid(axis="y", color="#dae3e6")
            ax[k].set_ylim(bottom=0)
            ax[k].set_xlim(start, end if k == 0 else 16)
            ax[k].axvspan(a["entry_s"], a["clear_s"], color="#56839a", alpha=0.09)
            ax[k].set_xlabel("仿真时间 / s")
        ax[0].set_title(name, color="#15384a", pad=14, loc="left")
        ax[0].axhline(100, linestyle="--", color="#903d39", lw=1)
        ax[0].set_ylabel("球心偏距 / mm")
        ax[1].axhline(half - 0.03, linestyle="--", color="#903d39", lw=1)
        ax[1].set_ylabel("外侧轮心距中线 / m")
        ax[1].set_ylim(top=max(half + 0.06, ax[1].get_ylim()[1]))
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="upper center", frameon=False, ncol=2)
    fig.tight_layout(rect=(0, 0.01, 1, 0.94), w_pad=2, h_pad=2)
    fig.savefig(target / "recovery.png", dpi=170)
    plt.close(fig)


def report(pairs, folder):
    all_rows, overview, by_group, links, samples, details = [], [], [], [], [], []
    center, changed, regressions = [], [], []
    summary = {}
    for source, dest in pairs:
        batch = dest.name
        require(batch not in summary, "重复批次")
        before, after = read_rows(source), read_rows(dest)
        require(len(before) == len(after), batch)
        rows = [compare(a, b, batch) for a, b in zip(before, after)]
        all_rows.extend(rows)
        summary[batch] = {}
        urls = [os.path.relpath(root / "index.html", folder) for root in (source, dest)]
        links.append(f"`{batch}`　[原控制]({urls[0]}) · [恢复控制]({urls[1]})")
        for r in rows:
            if r["old_pass"] and not r["new_pass"]:
                anchor = f"#{r['suite']}/{r['case']}"
                regressions.append(
                    [
                        batch,
                        r["version"].upper(),
                        f"[{r['case']}]({urls[1]}{anchor})",
                        "、".join(REASONS.get(k, k) for k in r["new_issues"].split("|")),
                        f"[原记录]({urls[0]}{anchor})",
                    ]
                )
        for v in ("v1", "v2"):
            sub = section(rows, version=v)
            s = result(sub)
            summary[batch][v] = s
            pair = s["paired"]
            actions = s["actions"]
            center.append(
                [
                    batch,
                    v.upper(),
                    f"{pair['old_common_inside_15']:.2%} / {pair['new_common_inside_15']:.2%}",
                    f"{pair['old_common_peak_mm']:.2f} / {pair['new_common_peak_mm']:.2f}",
                    actions["roll"],
                    actions["pitch"],
                    actions["load"],
                    actions["steering"],
                    actions["braking"],
                ]
            )
            different = [row for row in sub if not row["unchanged"]]
            if different:
                affected = result(different)
                s["changed"] = affected
                c = affected["paired"]
                changed.append(
                    [
                        batch,
                        v.upper(),
                        len(different),
                        f"{c['old_common_rms_mm']:.2f} / {c['new_common_rms_mm']:.2f}",
                        f"{c['old_common_peak_mm']:.2f} / {c['new_common_peak_mm']:.2f}",
                        f"{c['old_common_inside_15']:.2%} / {c['new_common_inside_15']:.2%}",
                    ]
                )
            overview.append(
                [
                    batch,
                    v.upper(),
                    s["cases"],
                    s["before"],
                    s["after"],
                    s["gained"],
                    s["lost"],
                    f"{s['off']['old']} / {s['off']['new']}",
                    f"{s['early']['old']} / {s['early']['new']}",
                    f"{pair['old_common_rms_mm']:.3f} / {pair['new_common_rms_mm']:.3f}",
                ]
            )
            for key in dict.fromkeys(r["suite"] for r in sub):
                group = result(section(sub, suite=key))
                by_group.append(
                    [
                        GROUPS[key],
                        v.upper(),
                        group["cases"],
                        group["before"],
                        group["after"],
                        group["gained"],
                        group["lost"],
                        group["same_replay"],
                    ]
                )
        for suite, case, name in EXAMPLES:
            match = [
                (a, b)
                for a, b in zip(before, after)
                if (a["suite"], a["case"], a["version"]) == (suite, case, "v2")
            ]
            if match:
                a, b = match[0]
                samples.append((name, a, b))
                for mode, row, url in zip(("原控制", "恢复控制"), (a, b), urls):
                    stop = "通过" if row["pass"] else LABELS.get(row["end"], row["end"]) + "，未过"
                    details.append(
                        [
                            f"[{name}]({url}#{suite}/{case})",
                            mode,
                            stop,
                            f"{row['duration_s']:.3f}",
                            f"{row['ball_peak_mm']:.2f}",
                            f"{row['max_abs_y_m']:.3f}",
                            f"{row['speed_mae']:.4f}",
                        ]
                    )
    csv_file(folder / "changes.csv", all_rows)
    (folder / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")
    text = [
        "# 单轮冲击后的航向和稳球",
        (
            "每一行都用同一版控制器对照 `adaptive` 和 `recovery`。逐对核对模型、初始条件、扰动、指令与时戳，从原生回放重新计算评分。"
            "新旧局不等长时，球位只比较双方都在运行的时段，再对各局等权平均。通过数仍使用原始完整窗口。"
        ),
        "[逐局变化](changes.csv) · [终止原因及干预统计](summary.json)",
        "## 完整结果",
        (
            "越界、提前终止和 RMS 均按原控制 / 恢复控制顺序排列。转好表示失败变通过，转差表示原通过变失败。"
            "越界与触地可以发生在同一局。不同批次包含刻意重复的条件。"
        ),
        table(
            [
                "批次",
                "版",
                "局数",
                "原通过",
                "新通过",
                "转好",
                "转差",
                "越界",
                "提前终止",
                "配对 RMS mm",
            ],
            overview,
        ),
    ]
    if samples:
        plot(samples, folder)
        text += [
            "## V2 冲击实例",
            "![冲击和轮迹](recovery.png)",
            "上排放大碰撞附近的球距，下排跟踪外侧轮心至停车。虚线是 100 mm 球距门槛和地图边界判据，浅色区间是原控制的过障时间。点击路面名称可查看该局两版的详细记录。",
            table(["路面", "控制", "判定", "运行 s", "峰值 mm", "车身横移 m", "车速 MAE m/s"], details),
        ]
    text += [
        "## 小球离中心多远",
        (
            "同一格中先列原控制，再列恢复控制。每局在共同窗口内统计球距不超过 15 mm 的时间占比与峰值，再对各局等权平均。"
            "后五列统计触发过对应动作的局数，同一局可触发多项。"
        ),
        table(
            [
                "批次",
                "版",
                "15 mm 内",
                "平均峰值 mm",
                "横滚补偿",
                "俯仰回摆",
                "负载响应",
                "航向恢复",
                "保护减速",
            ],
            center,
        ),
    ]
    if changed:
        text += [
            "下表只看轨迹产生变化的子集，便于判断实际介入时的表现。总体结论仍以完整结果为准。",
            table(["批次", "版", "局数", "RMS mm", "平均峰值 mm", "15 mm 内"], changed),
        ]
    if regressions:
        text += [
            "## 原通过、恢复控制未通过的工况",
            table(["批次", "版", "新记录", "未过项目", "对照"], regressions),
        ]
    text += [
        "## 分组与曲线",
        *links,
        "回放相同表示逐帧二进制记录的 SHA-256 未变。",
        table(["工况", "版", "局数", "原通过", "新通过", "转好", "转差", "回放相同"], by_group),
    ]
    (folder / "report.md").write_text("\n\n".join(text) + "\n")
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--pair", action="append", nargs=2, type=Path, required=True, metavar=("ORIGINAL", "RECOVERY")
    )
    p.add_argument("--out", type=Path, required=True)
    opt = p.parse_args()
    if not opt.out.resolve().is_relative_to(Path("run").resolve()):
        p.error("报告应保存在 run/ 下的新目录")
    opt.out.mkdir(parents=True, exist_ok=False)
    stats = report(opt.pair, opt.out)
    for batch, versions in stats.items():
        for v, d in versions.items():
            print(batch, v, d["before"], "->", d["after"], "/", d["cases"], "new losses", d["lost"])


if __name__ == "__main__":
    main()
