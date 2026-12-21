"""输出 MPC 和经典控制逐工况配对报告。先运行 tools/prediction.py。"""

import json
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
from statistics import mean

import matplotlib.pyplot as plt

root = Path(sys.argv[1] if len(sys.argv) > 1 else "run/v2/final")
base = (root / "tests").resolve()


def load(s):
    return json.loads((base / s).read_text())


def rms(s):
    m = load(s + "/prediction.json")
    return " / ".join(f"{m[k]['ball_mm']:.3f}" for k in ["10", "400"])


def table(h, values):
    return "\n".join(["| " + " | ".join(row) + " |" for row in [h, ["---"] * len(h), *values]])


def summary(folder):
    return load(Path(folder) / "summary.json")


def numbers(row, keys):
    return [f"{row[k]:.4f}" for k in keys]


def ball(r):
    return f"{r['ball_rms_mm']:.3f} / {r['ball_peak_mm']:.3f}"


rows = []
names = {"straight": "直行", "turn": "左转", "brake": "急停", "slalom": "连续换向"}
fig, axs = plt.subplots(4, 1, figsize=(12, 8), sharex=True, constrained_layout=True)
for ax, (scene, label) in zip(axs, names.items()):
    classical = summary("classical-" + scene)
    mpc = summary("mpc-" + scene)
    for j, k in enumerate(["low", "nominal"]):
        v = mpc[j]
        if not (v['pass'] and classical[j]['pass']):
            raise ValueError("报告输入未通过校验 v['pass'] and classical[j]['pass']")
        rows.append(
            [
                label,
                k,
                ball(classical[j]),
                ball(v),
                *numbers(v, ["speed_mae", "yaw_mae", "stop_mae"]),
                rms(f"mpc-{scene}/{k}") if j else "—",
            ]
        )
    for algo, color in [("classical", "#c77122"), ("mpc", "#007f80")]:
        f = base / f"{algo}-{scene}/nominal/telemetry.csv"
        with f.open() as stream:
            header = stream.readline().strip().split(",")
            indices = [header.index(key) for key in ("end_us", "ball_x", "ball_y")]
            t, x, y = np.loadtxt(stream, delimiter=",", usecols=indices, unpack=True)
        ax.plot(t * 1e-6, np.hypot(x, y) * 1000, label=algo.upper(), lw=1.5, color=color)
    ax.text(0.01, 0.83, scene.upper(), transform=ax.transAxes, fontsize=10, weight="bold", color="#234062")
    ax.set_ylim(bottom=0)
    ax.grid(alpha=0.18)
    ax.set_ylabel("Radius (mm)")
    ax.spines[["top", "right"]].set_visible(False)
axs[0].legend(frameon=False, ncol=2, loc="upper right")
axs[3].set_xlabel("Simulation time (s)")
fig.suptitle("TrayBot    /    Measured ball displacement    /    1.2 m/s    /    830 mm", color="#243954")
fig.savefig(root / "pair.png", dpi=155)
out = [
    "# V2 线性 MPC 验收",
    "固定 H = 830 mm，fixed_mass，标称 1.2 m/s，低速 0.3 m/s。与 V1 共享原始动力学、感知和内环。下表球位为 RMS / 峰值，单位 mm，速度、偏航和停车误差为 m/s、rad/s 和 m/s。预测列为源时刻之后 10 / 400 ms 的球位残差 RMS，包含外部指令变化。",
    "![两版轨迹](pair.png)",
    table(["轨迹", "速度", "V1 球位", "V2 球位", "V2 速度", "V2 偏航", "V2 停车", "预测误差 mm"], rows),
]
m = summary("stress")[0]
out.append(
    f"压力指令 3 m/s 时 V2 球位 {ball(m)} mm，预测误差 {rms('stress/stress')} mm。该试验不替代标称验收。"
)
d = load("compare/compare.json")["nominal"]["half_minus_full"]
out.append(
    f"标称半步减原步长，球 RMS {d['ball_rms_mm']:+.5f} mm、峰值 {d['ball_peak_mm']:+.5f} mm、速度误差 {d['speed_mae']:+.6f} m/s、偏航误差 {d['yaw_mae']:+.6f} rad/s，判定{'翻转' if d['flipped'] else '一致'}。四路峰矩差见 tests/compare/compare.json。"
)
rows = []
for label in ["M2", "M4", "M4-half", "stress-half", "jitter", "edge", "drop"]:
    j = summary(label)
    rows.append(
        [
            label,
            str(sum(r["pass"] for r in j)) + "/" + str(len(j)),
            f"{max(r['ball_rms_mm'] for r in j):.4f}",
            f"{max(r['ball_peak_mm'] for r in j):.4f}",
            f"{max(max(r['peak_Nm']) for r in j):.4f}",
            f"{max(r['max_slip_mps'] for r in j):.5f}",
        ]
    )
out += [
    "## 夹具、扰动及压力",
    table(["工况", "通过数", "最大 RMS mm", "最大峰值 mm", "最大转矩 N·m", "最大轮滑 m/s"], rows),
]
rows = []
for r in summary("M4"):
    rows.append(
        [
            str(r["trial"]["seed"]),
            str(r["trial"]["delay_us"] // 1000),
            ball(r),
            *numbers(r, ["speed_mae", "yaw_mae", "stop_mae"]),
            r["end"],
        ]
    )
out.append(table(["种子", "延迟 ms", "RMS / 峰值 mm", "速度", "偏航", "停车", "终止"], rows))
rows = []
allruns = []
for row in load("sweep/sweep.json"):
    info = []
    for mode in ["recomputed", "defaultK"]:
        path = base / "sweep" / row["path"] / mode
        records = [r for f in path.rglob("summary.json") for r in load(f)]
        allruns += records
        info.extend([f"{sum(r['pass'] for r in records)}/{len(records)}", ball(summary(path / "M3")[1])])
    rows.append([str(row["H_mm"]), row["mode"], *info])
out += [
    "## 高度与控制增益",
    "含 M1 对照、重算 K 时的 M2、M3 和压力局。M1 锁盘无球控，沿用经典内环。球位为标称的 RMS / 峰值。",
    table(["高度", "立柱", "重算通过", "重算 mm", "默认 K 通过", "默认 K mm"], rows),
]
out.append(
    f"合计 {len(allruns)} 局，最差瞬时力矩余量 {min(min(r['min_reserve_Nm']) for r in allruns):.5f} N·m，球接触力最高 {max(r['peak']['ball_force_N'] for r in allruns):.4f} N。逐时段选型包络在 tests/sweep 下的 events.csv 和 metrics.json。"
)
m = summary("mpc-turn")[1]
q = m["mpc"]
out += [
    "## 求解与故障保护",
    f"标称离线平均迭代 {q['iterations_mean']:.2f} 次，最多 {q['iterations_max']:.0f} 次，最大相对残差 {q['max_residual']:.3g}。松弛量仅限预测，实发受公共限幅。",
]
out.append(
    table(
        ["约束", "最大松弛 SI"],
        [
            [k, f"{v:.7f}"]
            for k, v in zip(
                ["球位置", "速度", "角度", "角速度", "线加速度", "力矩", "加加速度", "角加速度"],
                q["slack_max"],
            )
        ],
    )
)
bench = load("../realtime/bench.json")
rows = []
for name in ["compute", "record", "gui"]:
    jobs = bench[name]["jobs"]
    s = [j["timings_us"]["mpc"] for j in jobs]
    if not (all((j['valid'] and j['pass'] for j in jobs))):
        raise ValueError("报告输入未通过校验 all((j['valid'] and j['pass'] for j in jobs))")
    rows.append(
        [
            name,
            f"{mean(j['rtf'] for j in jobs):.6f}",
            f"{mean(j['cpu_percent'] for j in jobs):.2f}",
            *[f"{mean(j[k] for j in s):.2f}" for k in ["p50", "p95", "p99"]],
            f"{max(j['max'] for j in s):.2f}",
            str(sum(j["mpc"]["status"]["timeout"] + j["mpc"]["status"]["stale"] for j in jobs)),
            str(sum(j.get("log_drops", 0) for j in jobs)),
        ]
    )
out.append(
    table(["模式", "RTF", "CPU %", "求解 P50 µs", "P95", "P99", "最大", "超时和过期", "日志丢失"], rows)
)
jobs = bench["gui"]["jobs"]
out.append(
    f"窗口五局平均 {mean(j['fps'] for j in jobs):.2f} FPS，最低滑动秒 {min(j['graphics']['min_rolling_fps'] for j in jobs)} 帧。与离线模式逐帧一致 {sum(j.get('identical', False) for j in jobs)}/5。各模式均先预热，分项计时、每次残差、提交与消费状态及帧数详见 realtime/bench.json 和相应工况 mpc.csv。"
)
out.append("初始无观测与首次求解等待单独列出。正常实时预算为 6000 µs。实体控制器实时性尚未验证。")
data = root.parent if root == Path("run/v2/final") else root
if (data / "deadline/metrics.json").exists():
    fault = json.loads((data / "deadline/metrics.json").read_text())
    replay = json.loads((data / "deadline-verify/replay.json").read_text())
    if not (fault['valid'] and fault['pass'] and replay['pass'] and (replay['first_difference'] is None)):
        raise ValueError("报告输入未通过校验 fault['valid'] and fault['pass'] and replay['pass'] and (replay['first_difference'] is None)")
    out.append(
        f"在 `{data}/deadline` 将求解预算压缩至 {fault['trial']['budget_us']} µs，"
        f"实测 {fault['mpc']['status']['timeout']} 次超时。经典回退完成全程，重新积分无差异。"
    )
(root / "report.md").write_text("\n\n".join(out) + "\n")
print("reported", len(allruns), "runs, bench", bench["pass"])
