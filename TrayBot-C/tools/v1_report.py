"""汇总 V1 真实动力学实验。仅在批量运行和图形基准结束后执行。"""

import json
import sys
from pathlib import Path
from statistics import mean

root = Path(sys.argv[1] if len(sys.argv) > 1 else "run/v1")
base = root / "tests"


def read(path):
    return json.loads((base / path).read_text())


def runs(path):
    return read(f"{path}/summary.json")


def yes(ok):
    return "通过" if ok else "失败"


def fmt(v, places=3):
    return "无" if v is None else f"{v:.{places}f}"


def pair(a, places=3):
    return " / ".join(fmt(x, places) for x in a)


out = []


def section(title):
    out.append(f"\n## {title}\n")


def table(h, rows):
    out.append("| " + " | ".join(h) + " |")
    out.append("|" + "---|" * len(h))
    out.extend("| " + " | ".join(map(str, row)) + " |" for row in rows)
    out.append("")


def check(r):
    if not (r['valid'] and r['log_drops'] == 0 and (r['log_frames'] == r['counts']['physics'])):
        raise ValueError(r.get('path'))


def row3(k, r):
    check(r)
    return [
        k,
        yes(r["pass"]),
        fmt(r["duration_s"]),
        fmt(r["ball_rms_mm"]),
        fmt(r["ball_peak_mm"]),
        fmt(r["speed_mae"], 5),
        fmt(r["yaw_mae"], 5),
        fmt(r["stop_mae"], 5),
        fmt(max(r["peak_Nm"])),
    ]


out.append("# TrayBot V1 全释放仿真验收\n")
out.append(
    "在 Ubuntu 24.04 WSL2 以 MuJoCo 4.2.0、C++20、Release 运行。默认 830 mm、固定质量、种子 0。物理步长 1 ms，半步组 0.5 ms，采样和控制周期不变。结果仅限仿真。"
)
out.append(
    f"以下路径相对 `{root}`。批测命令在 `tests/logs/commands.sh`。每局含模型、初态、配置、控制请求、实发力矩、320 位光幕、时间戳、轨迹、指标与回放。"
)
section("M0 装配与 M1 锁盘固球")
m = read("M0/metrics.json")
a = m["clearance"]
out.append(
    f"完整自由体 nq/nv/nu 为 {m['nq']}/{m['nv']}/{m['nu']}，{m['mass']:.3f} kg，质心高 {m['cg_m'] * 1000:.3f} mm。四路脉冲、两轴 {m['combinations']} 组姿态、独立 {a['pairs']} 对间隙检查通过。最紧为 M1 壳体与盘面，网格 {a['grid_mm']:.4f} mm，连续角域下界 {a['bound_mm']:.4f} mm，要求 ≥3 mm。5° 斜面单球实测 {m['slope']['m_s2']:.6f} m/s²，理论 {m['slope']['theory']:.6f}，在 ±10% 内。该项只检验自由滚动。\n"
)
table(
    ["初始俯仰 °", "10 s", "末 2 s 最大俯仰 °", "末 2 s 最大速度 m/s", "末段峰矩 N·m", "全段峰矩 N·m"],
    [
        [
            r["trial"]["tilt_deg"],
            yes(r["pass"]),
            fmt(r["last2_max_pitch_deg"], 6),
            fmt(r["last2_max_speed"], 7),
            fmt(r["last2_max_Nm"], 7),
            fmt(max(r["peak_Nm"])),
        ]
        for r in runs("M1")
    ],
)
out.append(
    "要求末 2 s 绝对俯仰角 <0.5°、绝对速度 <0.05 m/s。每个初角的 `tests/M1/tilt*/curves.png` 同时显示全段和末段。"
)
section("M2 固定底座双轴和自由球")
out.append(
    "200 Hz、延迟 5 ms。5 s 内进入 15 mm 并保持至少 2 s，原始每轴 RMS ≤2 mm。原始坐标对准采样时刻，估计值对准控制时刻，均按 X / Y 列出。\n"
)
table(
    ["初位 mm", "结果", "连续保持起点 s", "原始 RMS mm", "估计 RMS mm", "估计速度 RMS m/s"],
    [
        [
            pair([v * 1000 for v in r["trial"]["offset_m"]], 0),
            yes(r["pass"]),
            fmt(r["settled_s"]),
            pair(r["raw_rms_mm"]),
            pair(r["estimate_rms_mm"]),
            pair(r["estimate_speed_rms"], 5),
        ]
        for r in runs("M2")
    ],
)
section("M3 全车闭环与压力试验")
out.append(
    "全释放，0～2 s 站稳，2 s 起步，6 s 进入左转，9 s 回正，11 s 制动，16 s 结束。倒地、倾角超过 35°、碰框、落球、接管或重置判失败。球半径 RMS ≤30 mm、峰值 ≤100 mm，4.5～5.8 s 的速度 MAE ≤0.1 m/s，7～8.5 s 偏航 MAE ≤0.1 rad/s，最后 1 s 平均绝对车速 ≤0.05 m/s。3 m/s 仅为压力工况。\n"
)
headers = ["工况", "结论", "时长 s", "RMS mm", "峰值 mm", "速度 MAE", "偏航 MAE", "停车 MAE", "峰矩 N·m"]
comp = read("compare/compare.json")
table(
    headers,
    [
        row3(k, r)
        for k, r in zip(
            ["低速 0.3", "标称 1.2", "压力 3.0", "低速半步", "标称半步", "压力半步"],
            runs("M3")
            + runs("stress")
            + [comp[k]["half"] for k in ["low", "nominal"]]
            + runs("stress-half"),
        )
    ],
)
rows = []
for k in ["low", "nominal"]:
    r = comp[k]
    d = r["half_minus_full"]
    out.append(
        f"{k} 半步减原步长，RMS {d['ball_rms_mm']:+.5f} mm，峰值 {d['ball_peak_mm']:+.5f} mm，速度 MAE {d['speed_mae']:+.6f} m/s，四路峰矩差 {pair(d['peak_Nm'], 6)} N·m，判定{'翻转' if d['flipped'] else '一致'}。\n"
    )
    for mode in ["level", "feedforward", "closed_loop"]:
        j = r[mode]
        rows.append(
            [
                k,
                mode,
                yes(j["pass"]),
                j["end"],
                fmt(j["duration_s"]),
                fmt(r["common_s"]),
                fmt(j["common_rms_mm"]),
            ]
        )
table(["速度", "策略", "判定", "终止", "存活 s", "共同窗口 s", "共同 RMS mm"], rows)
out.append(
    "共同窗口截止于最早碰框时刻。低速仅前馈在短窗口内偏差更小，未完成整段任务。失败录像见 `media/{low,nominal}-{level,feedforward}.mp4`，三组曲线在 `tests/compare/`。"
)
section("M4 扰动与传感器对照")
a = runs("M4")
out.append(
    f"初球在 30 mm 圆内按面积均匀采样，初始倾角等概率 ±1°，延迟离散均匀抽取 5～15 ms。偶数左转，奇数右转，各 10 局。通过 {sum(j['pass'] for j in a)}/20，目标至少 18/20。半步通过 {sum(j['pass'] for j in runs('M4-half'))}/20。\n"
)
rows = []
for j in a:
    check(j)
    t = j["trial"]
    rows.append(
        [
            t["seed"],
            "左" if t["yaw"] > 0 else "右",
            pair([v * 1000 for v in t["offset_m"]], 2),
            fmt(t["tilt_deg"], 0),
            int(t["delay_us"] / 1000),
            fmt(j["ball_rms_mm"]),
            fmt(j["ball_peak_mm"]),
            fmt(j["speed_mae"], 5),
            fmt(j["yaw_mae"], 5),
            fmt(j["stop_mae"], 5),
            yes(j["pass"]),
            fmt(j.get("failure_s")),
        ]
    )
table(
    [
        "种子",
        "方向",
        "X / Y mm",
        "倾角 °",
        "延迟 ms",
        "RMS mm",
        "峰值 mm",
        "速度 MAE",
        "偏航 MAE",
        "停车 MAE",
        "判定",
        "首败 s",
    ],
    rows,
)
rows = []
for name in ["edge", "drop", "jitter", "blind"]:
    for j in runs(name):
        rows.append(
            [
                name,
                j["path"],
                yes(j["pass"]),
                fmt(j["ball_rms_mm"]),
                fmt(j["speed_mae"]),
                j["counts"]["drop"],
                j["counts"]["late"],
                fmt(j["loss_fraction"] * 100, 2),
                pair(j["raw_rms_mm"]),
            ]
        )
table(["扰动", "速度", "结果", "RMS mm", "速度 MAE", "丢帧", "迟到", "损失 %", "原始 RMS mm"], rows)
blind = runs("blind")
if not (all((not r['pass'] and r['speed_mae'] > 0.1 and (r['yaw_mae'] > 0.1) for r in blind))):
    raise ValueError("报告输入未通过校验 all((not r['pass'] and r['speed_mae'] > 0.1 and (r['yaw_mae'] > 0.1) for r in blind))")
out.append(
    "edge 为两端光束分别有 10% 概率漏判，drop 为 10% 整帧缺失，jitter 为独立均匀 ±5 ms，blind 为完全失明的负对照。末帧仍在传播时从损失率分母排除。盲行两局均因车速和偏航跟踪不达标而失败，停车保球未计为通过。"
)
section("十组高度与增益对照")
rows = []
wide = []
for item in read("sweep/sweep.json"):
    for label in ["recomputed", "defaultK"]:
        path = "sweep/" + item["path"] + "/" + label
        allrows = []
        for case in ["M1", "M2", "M3", "stress"] if label == "recomputed" else ["M1", "M3", "stress"]:
            for j in runs(path + "/" + case):
                check(j)
                j["folder"] = path + "/" + case + "/" + j["path"]
                allrows.append(j)
                wide.append(j)
        a, b = runs(path + "/M3")
        rows.append(
            [
                item["H_mm"],
                item["mode"],
                label,
                "通过" if item["M0"]["pass"] else "失败",
                f"{sum(j['pass'] for j in allrows)}/{len(allrows)}",
                fmt(a["ball_rms_mm"]),
                fmt(b["ball_rms_mm"]),
                fmt(b["ball_peak_mm"]),
                fmt(max(max(j["peak_Nm"]) for j in allrows)),
            ]
        )
table(["H mm", "立柱", "K", "M0", "含压力通过", "低速 RMS", "标称 RMS", "标称峰值", "最大力矩"], rows)
out.append(
    "recomputed 每组 12 局，含 M1 四局、M2 五局、M3 两局和压力一局。defaultK 复用 830 mm 固定质量 K，底座固定的 M2 没有平衡反馈，不重复计算。球单位 mm，力矩单位 N·m。"
)
section("选型包络与余量")
worst = max(wide, key=lambda j: max(j["peak_Nm"]))
out.append(
    f"合计 {len(wide)} 局，峰矩 {max(worst['peak_Nm']):.5f} N·m 位于 {worst['folder']}，四路最小瞬时余量 {min(min(j['min_reserve_Nm']) for j in wide):.5f} N·m，最大限幅占比 {max(j['saturation_fraction'] for j in wide):.4%}，最大轮滑 {max(j['max_slip_mps'] for j in wide):.5f} m/s。仅使用连续力矩和转速曲线。\n"
)
rows = []
for name in sorted(worst["peak"]):
    j = max(wide, key=lambda j: j["peak"][name])
    rows.append(
        [
            name,
            fmt(j["peak"][name], 5),
            sum(row["over_budget_s"][name] > 0 for row in wide),
            fmt(max(r["over_budget_s"][name] for r in wide)),
            j["folder"],
        ]
    )
table(["量", "峰值", "曾越界局数", "最长累计越界 s", "峰值工况"], rows)
out.append(
    "sizing_only 是电机预估包络。初态轮地恰好接触，首拍轴心加速度可达 g。M1 大角度释放与 3 m/s 压力工况也可能超出设计包络。越界时段按位保存在 events.csv 和 telemetry.csv，未从峰值剔除。重新核对转速下实发和余量，本轮仿真不构成电机热、结构强度或实机安全证明。"
)
section("M5 实时与一致性")
bench = read("../realtime/bench.json")
if not (bench['pass']):
    raise ValueError("报告输入未通过校验 bench['pass']")
rows = []
timing = []
for name in ["compute", "record", "gui"]:
    jobs = bench[name]["jobs"]
    if not (len(jobs) == 5 and all((j['pass'] and j.get('identical', True) for j in jobs))):
        raise ValueError("报告输入未通过校验 len(jobs) == 5 and all((j['pass'] and j.get('identical', True) for j in jobs))")

    def avg(key, records=jobs):
        return mean(j[key] for j in records)

    rows.append(
        [
            name,
            fmt(avg("rtf"), 6),
            fmt(avg("steps_s"), 1),
            fmt(avg("cpu_percent"), 1),
            fmt(avg("sleep_s"), 4),
            fmt(avg("compute_rtf"), 2),
            fmt(avg("fps"), 2) if name == "gui" else "—",
            sum(j.get("log_drops", 0) for j in jobs),
        ]
    )
    for part in ["sense", "estimate", "control", "physics", "step"]:
        samples = [j["timings_us"][part] for j in jobs]
        timing.append(
            [name, part]
            + [fmt(mean(s[k] for s in samples)) for k in ["p50", "p95", "p99"]]
            + [fmt(max(s["max"] for s in samples))]
        )
out.append(
    "各模式预热 1 局，再实测 5 局，每局 16 s。CPU 为进程 CPU 秒数除以单调墙钟秒数，100% 对应单个逻辑核。compute 不写轨迹，record 含异步写盘，gui 为带记录实时窗口。\n"
)
table(["模式", "平均 RTF", "步/s", "CPU %", "休眠 s", "扣休眠倍率", "平均 FPS", "日志丢失"], rows)
jobs = bench["gui"]["jobs"]
q = jobs[0]["graphics"]
out.append(
    f"图形后端 {q['renderer']}，{q['version']}。1440×900，最低滑动秒 {min(j['graphics']['min_rolling_fps'] for j in jobs)} 帧，最差 P99 帧间隔 {max(j['graphics']['p99_ms'] for j in jobs):.3f} ms。快照队列丢失 {sum(j['frame_drops'] for j in jobs)} 帧。按展示频率合并 {sum(j['coalesced_snapshots'] for j in jobs)} 份中间状态。自动窗口与无窗口回放逐帧一致，球 RMS、峰值、速度 MAE 和四路峰矩差均为零。\n"
)
out.append(
    "计时单位 µs，P50 / P95 / P99 为各局分位数均值，最大值取五次极大值。完整数据见 `realtime/bench.json`。\n"
)
table(["模式", "分项", "P50", "P95", "P99", "最大值"], timing)
out.append(
    "控制器仅访问延迟后的测量与估计、已知参数和指令。仿真真值用于几何传感器、计分、记录和显示。实体手柄暂缓，SDL2 虚拟手柄覆盖轴向、死区和断开。实物机器人、热极限和硬件闭环均未测。"
)
(root / "report.md").write_text("\n".join(out) + "\n")
print(
    f"{len(wide)} sweep trials, {sum(r['pass'] for r in wide)} passed, {len(jobs)} GPU trials. {root}/report.md"
)
