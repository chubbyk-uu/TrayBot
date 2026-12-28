# 横滚失稳要分两类查

> 本文记录当时的实验和取舍。现在试驾或复测，请先看[两轮 D250 总结](../../D250-Milestone.md)。

**连续单轮冲击时，V2.1 经常已在快速恢复，球仍会越线。驾驶场横坡切入时，球已经甩到另一侧，快速恢复却很少介入。** 这两类工况下，V2.1 横滚电机都没有触发公共力矩限幅。下一步先核对控制器何时要求反向倾盘、实际盘面何时开始刹球。单凭球偏大，无法判断电机需要多大扭矩。

本轮按[原驾驶清单](Drive-Baseline.md)复跑 D250、830 mm 固定质量、`mpc21 + recovery` 自由球仿真。每个步长取运动档连续颠簸 180 条、驾驶场横坡补测 72 条和新实录 4 条。1 ms 和 0.5 ms 合计 512 局，[原评分字段](../../../rl/drive_run.py)全部复现。PPO 和 SAC 沿用原逐场表。未更改控制器、物理或评分。

## V2.1 的快速恢复什么时候介入

下表把提前终止或整局球距峰值超过 100 mm 的场次列为排查对象。统计从最大球偏前 2 s 到峰值时刻，按物理步检查是否至少有一拍 `rollRecovery` 为真。提前终止只看已有轨迹。100 mm 是评分线，碰框另按碰撞事件记录。

| 场景 | 1 ms 排查场数 | 其中快速恢复介入 | 0.5 ms 排查场数 | 其中快速恢复介入 |
|---|---:|---:|---:|---:|
| 运动档连续颠簸 180 条 | 16 | 16 | 16 | 16 |
| 驾驶场横坡补测 72 条 | 40 | 1 | 41 | 1 |
| 上一行中球峰仍在横坡车道的子集 | 13 | 1 | 13 | 1 |

- 连续颠簸两档步长的 16 场都包含同侧单轮台阶 7 场、交替台阶 7 场、交替横坡 2 场。另有 28 / 33 场也进过快速恢复，仍跑满且守住了 100 mm。**介入本身不能说明恢复有害或有效。** 先查反向动作相对第二次冲击和驶离时刻是否合适。
- 横坡补测包括斜切和回拨。按整局球峰位置分，1 ms 的 40 场中有 26 场已进入相邻纵坡、1 场进入起伏路。单看峰值还在横坡的 13 场，两个步长都只有 1 场进过快速恢复。应分开看横坡内换边、坡肩卸载和跨道冲击。
- 四条新实录中，1 ms 标准档、运动档 1、运动档 2 的球峰分别为 160.7、180.7、138.9 mm，三局全程都没进入快速恢复。台阶实录则在球峰前 2 s 内介入了 158 ms。半步长的走线和峰值时刻有变化，运动档 2 在 64.15 s 附近碰框，峰前已有 500 ms 快速恢复。

[现有触发条件](../../../src/control.cpp)同时要求有横向扰动记录、估计车速绝对值超过 1.6 m/s、机身横滚陀螺读数绝对值超过 0.3 rad/s、偏航角速度偏离内部需求超过 0.5 rad/s，并且横滚还在向外发展。触发后保持 300 ms，可重复触发。一般的姿态补偿和横滚阻尼另有逻辑。快速恢复没有介入时，云台仍在控制。

**值得验证的猜想**是横坡切入时支点横向运动很大，偏航却仍跟着指令。1 ms 的前三条新实录在峰前 2 s 内，实际偏航角速度与内部需求的最大差仅 0.233、0.289、0.292 rad/s。这里用仿真真值做离线对照，控制器触发用的是已到达的估计值。下一步逐拍记录各条件，核对是否存在漏检，同时检查正常转弯会不会误触发。不能据此直接下调阈值。

## 同样查横滚，学习策略要看什么

在[主清单](../../../reference/drive-suite/scores.tsv.gz)和[横坡补测](../../../reference/drive-suite/switch/scores.tsv.gz)里筛选 1 ms 自由球。分母沿用上面的排查口径，分子是其中整局至少一次横滚力矩请求被公共执行器截限的场数。

| 场景 | V2.1 | Joint PPO 配组合云台 | SAC 8050 配 1700 |
|---|---:|---:|---:|
| 运动档连续颠簸 | 0/16 | 34/34 | 20/20 |
| 驾驶场横坡补测 | 0/40 | 5/55 | 20/51 |

连续颠簸中，跑满且球峰守住 100 mm 的 PPO 和 SAC 也分别有 105/146 和 138/160 场触发横滚限幅。截限包括转速降额。不能靠压低力矩峰值判断改进，要查限幅持续多久、轮子何时卸载、云台反打后球是否减速、车身是否继续外倾。横坡补测中两套学习策略也有大量未截限的失分，需另查目标方向和相位。

**现有记录有一个重要限制。** [回放入口](../../../rl/v76pure.cpp)在 V2.1 自由球时分别记录整形前后的关节目标。学习策略的 `target_r` 与 `goal_r` 都写入同一个关节目标。两者之差为零不能证明没有延迟。下次要同时记录网络输出的世界系目标、换算后的关节目标、实角与世界系盘面姿态。比较执行器响应时分别对齐指令到达、策略更新和实发力矩的时间。

## 复核

[V2.1 逐场附表](../../../reference/drive-roll/mpc21.tsv.gz)按 `id` 和 `dt` 定位。主表和补测各自编号，跨表不能只用 `key`。`fast_ms` 为全程介入时长，`fast_pre_ms` 为峰前 2 s 内介入时长。`peak_w_err`、`pre_max_v`、`peak_err_deg` 分别是该窗内偏航速率误差、车速和横滚关节跟踪误差的绝对峰值，单位 rad/s、m/s、度。`sat_ms` 和 `tau` 为全程横滚力矩截限时长和实发绝对峰值，单位 ms、N·m。

在[训练环境](../../Training.md)下从 `TrayBot-C/` 运行。示例复核四条新实录，去掉筛选行可逐条复查全部 512 局。完整复跑将输出重定向到独立目录。

~~~bash
set -e
(cd reference/drive-suite && sha256sum -c --quiet SHA256SUMS)
(cd reference/drive-roll && sha256sum -c --quiet SHA256SUMS)
out=$(mktemp -d run/drive-roll-check-XXXXXXXX)
PYTHONPATH=build-rl:rl:tools python - > "$out/check.log" 2>&1 <<'PY'
from pathlib import Path
import numpy as np
from drive_run import cases, capture
from drive_suite import trace, WEIGHTS
from v8_archive import read
specs = {s["id"]: s for name in ("plan", "switch") for s in cases(WEIGHTS / (name + ".jsonl.gz"))}
rows = read(Path("reference/drive-roll/mpc21.tsv.gz"))
rows = [r for r in rows if r["group"] == "record"]
for r in rows:
    half = r["dt"] == "0.5"
    hz = 2000 if half else 1000
    end, d = trace(specs[r["id"]], half, False)
    score = capture(d, end, False, half)
    j = int(np.hypot(d["bx"], d["by"]).argmax())
    w = slice(max(0, j + 1 - 2*hz), j + 1)
    assert end == r["end"] and score["peak_mm"] == float(r["peak_mm"])
    assert score["roll_sat_ms"] == float(r["sat_ms"])
    assert d["roll_recovery"][w].sum()*1000/hz == float(r["fast_pre_ms"])
print(len(rows), "OK")
PY
tail -1 "$out/check.log"
~~~
