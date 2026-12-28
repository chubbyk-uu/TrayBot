# 测试与回放

先[编译原生程序](../README.md#构建)，下面的命令在 `TrayBot-C/` 运行。用无窗口版就能重现车辆动力学。`--out` 指向的新目录不能已有数据，省略时程序自动分配目录。退出码 0 表示通过，1 表示指标未过，2 表示配置或运行错误。

## 选对复测入口

- 复算最新驾驶场成绩只需 `python3 tools/d250_summary.py`。[两轮车总结](D250-Milestone.md)说明跑满、球峰和严格通过的区别。
- 要给两台车喂同一段摇杆指令，照[当前交接](../STATUS.md#复核与交接)跑 90 秒运动档。各车都与自己的原始记录比对，不能要求两车轨迹相同。使用完整的 `reference/sport` 输入时，时长需覆盖最后一条指令。
- 要评测一条自动驾驶路线，使用下面的 `road` 入口。V2.2 和 `sac-drive` 限手动驾驶模式，不能直接替换下面的控制器名。

## 怎样比较两版控制器

1. **先复现第一处异常。** 留下异常前后的轨迹，固定种子重跑。依次核对单位与符号、坐标变换、采样与到达时刻、轮地接触、力矩请求和实际饱和。用手柄实录时还要对照轮迹，确认两车压到了同一处障碍。
2. **在开发工况做小对照。** 每次只改必要变量，记下原值、理由和实测差异。不要按场景编号、种子或障碍尺寸写专用逻辑。机械、驱动或判据可以另做对照，原成绩保留。
3. **按原指令、路况、种子和评分窗口复测。** 分组列出救回、新增失败和失败类型变化。碰框、落球、倒地、倾角越界、人工重置或接管都记失败。碰框变成倾倒仍算失败。`--observe-tilt` 只用于观察越过 35° 后的运动。数值错误或验收记录缺失单列无效，保留现场排查。
4. **把存活和精度分开看。** 在共同存活时段、共同完赛和共同通过场次分别比较跟速、转向、稳球和计算开销。车停下来保住了球，也要检查有没有跟上驾驶指令。按[整车取舍原则](../../AGENTS.md#控制优化与验收)判断哪些退步可以接受。

### 球穿过盘心后能否刹住

自由球试验同时报告球距和球心相对托盘平面速率的 RMS 与峰值。注明来源和时间窗，瞬时速度与差分均速分开比较。险情分前后、左右看有符号速度，再看径向外滚速度、穿心速度和对侧球峰。快速回中本身不算退步，球速用于诊断和选型，不另设通过门槛。

例如横坡换边时，取同一横轴上的有符号球位 `b` 和球速 `v`。假设响应延迟 `τ` 内保持原速，随后以 `a > 0` 匀减速，估算刹停位置为 `b + τv + v|v|/(2a)`。用轨迹检查响应延迟、实际减速度和对侧余量。这个估算不能保证安全。[托盘训练报告](RL2-Tray.md)有实际对照。

## 跑一条路，再核对回放

~~~bash
mkdir -p run
z=$(mktemp -d run/route-XXXXXXXX)
./build/traybot road --headless --controller mpc21 --terrain route --grade-deg 12 \
  --relief-mm 20 --length-m 6 --target-mps 1.2 --out "$z/mpc21"
./build/traybot replay --run "$z/mpc21" --verify --out "$z/verify"
~~~

车以 1.2 m/s 为目标速度，跑过 12° 的坡和 20 mm 的高差。查看 `$z/mpc21/metrics.json` 判断这一局是否通过。`$z/verify/replay.json` 记录重新积分后的首个差异和指标偏差。同一构建可逐帧比较，跨平台还需核对指标容差。

### 回放与记录

在同一终端里接着运行下面的命令。装好桌面版后可以慢放、查看机构运动或导出视频。导出视频还需要 FFmpeg。

~~~bash
./build-ui/traybot replay --run "$z/mpc21" --speed 0.25
./build-ui/traybot replay --run "$z/mpc21" --illustrate
bash tools/video.sh "$z/mpc21" "$z/movie"
~~~

| 文件 | 能查到什么 |
|---|---|
| `manifest.json`、`model.xml` | 车型、初态、增益、模型、构建和库版本 |
| `metrics.json` | 成败、停止原因、误差和计时 |
| `inputs.csv`、`replay.bin` | 驾驶和窗口输入、双精度回放快照 |
| `telemetry.csv` | `t_us` 时刻的测量、估计、请求、限幅与实际力矩，`end_us` 时刻的积分结果 |
| `ir.csv` | 光幕采样与到达时刻、丢帧、遮挡位图和只供评估的真值 |
| `events.csv` | `budget_mask` 从低位到高位依次表示车体倾角、角速、角加速度、轮轴线加速度、球接触力、关节角、关节速度、关节加速度、球轴向偏距和云台轴心线加速度 |

回放和机构动画只展示已有记录。要验证控制器或物理模型的改动，请重新仿真。要比较两版对相同手柄输入的响应，可用这份 90 秒运动档记录。

~~~bash
./build/traybot drive --controller mpc21 --drive-profile sport --headless --inputs reference/sport --duration-s 90
~~~

## 换路况

`--side` 选左轮、右轮或双轮，`--target-mps` 设车速，`--speed` 只调播放或运行倍率。当前默认用 `--stabilization recovery`，早期对照还用过 `standard` 和 `adaptive`。详见[路面生成与批量测试](Roads.md)。

前六条示例需要桌面版，可以单独运行。最后两条要按顺序执行，先生成一批小规模路测，再用[分析环境](../README.md#离线机械校核与绘图)出报告。

~~~bash
./build-ui/traybot demo --controller classical --terrain uphill --grade-deg 12 --camera 2
./build-ui/traybot demo --controller mpc --terrain downhill --grade-deg 12 --camera 2
./build-ui/traybot demo --controller mpc --terrain rough --relief-mm 10
./build-ui/traybot demo --controller mpc --terrain step --side left --relief-mm 10 --sharp --speed 0.25
./build-ui/traybot demo --controller classical --terrain groove --side left --relief-mm 10 --length-m 0.22 --target-mps 2.6 --camera 6
./build-ui/traybot demo --controller mpc --terrain pit --side left --relief-mm 40 --length-m 0.24 --target-mps 3 --camera 4 --speed 0.25
./build/traybot road --headless --terrain pit --side right --relief-mm 20 --controller mpc
python3 tools/roads.py --suite smoke --out run/my-check
python3 tools/road_report.py run/my-check
~~~

## 公开测试和历史清单

[D250 公开清单](Course.md)包含常规 156 场、挑战 156 场和边界 40 场。三组分开看。第一条 Python 命令用已有成绩比较 V2.1 与一份残差 PPO 策略，第二条重新仿真 352 场，完整日志写入实验目录。

~~~bash
mkdir -p run
z=$(mktemp -d run/course-XXXXXXXX)
python3 tools/course_compare.py reference/course-v1/mpc21.tsv reference/course-v1/B-0250.tsv > "$z/paired.json"
python3 tools/course.py --controller mpc21 --jobs 12 --out "$z/mpc21" > "$z/mpc21.log" 2>&1
~~~

更早的 2,619 场清单包含极限试验和重复诊断。D250 的 V2.1 在[时钟修复后](ReviewFixes.md)通过 2,383 场，其中常规组 567 场全过。它与现在的公开清单难度不同。复现原车 V1、V2 的 [10,476 条记录](../reference/road-cases.tsv)请看[换机说明](Restore.md#批量复验)。

## 在同一条路上对比 V2.1 和 V2.2

下面用 1.2 m/s 跑一条 12° 的混合路线。先跑 V2.1，再分别开启轮端优化（`allocation`）、云台前馈（`pivot`）和两者联用（`coupled`）。这三个选项都要配合 `--controller mpc21` 和默认的 `recovery` 使用，每次只能选一个。

~~~bash
mkdir -p run
z=$(mktemp -d run/compare-v22-XXXXXXXX)
route=(road --headless --controller mpc21 --terrain route --grade-deg 12
       --relief-mm 20 --length-m 6 --target-mps 1.2)
./build/traybot "${route[@]}" --out "$z/mpc21"
for study in allocation pivot coupled; do
    ./build/traybot "${route[@]}" --control-study "$study" --out "$z/$study"
done
~~~

本机复测时，四组都跑完并通过。下表取自各目录的 `metrics.json`。

| 目录 | 球距 RMS（mm） | 球距峰值（mm） | 速度 MAE（m/s） |
|---|---:|---:|---:|
| `mpc21` | 6.42 | 35.84 | 0.0729 |
| `allocation` | 7.74 | 41.36 | 0.0710 |
| `pivot` | 6.45 | 39.55 | 0.0697 |
| `coupled` | 6.27 | 40.69 | 0.0705 |

联用时，全程球距 RMS 最小，但球最远滚到了离盘心 40.69 mm 的位置，比 V2.1 多了约 4.85 mm。用 `./build-ui/traybot replay --run "$z/coupled" --speed 0.25` 可以慢放观察。

单条路线只展示一种情况。[V2.2 试验记录](WheelAllocation.md)列出了 2,619 场原清单和 960 场新随机工况的结果，包括新增通过、退步和实测入段速度。[配对数据](../reference/d250-wheel-study.json)随仓库提供。

## 平地验收和性能测试

[设计第 6、7 节](../TrayBot-Design.md)定义了装配、停止条件和评分窗口。M1 固定球和云台，M2 固定底座，M3 和 M4 释放整车及小球。只有 M3 的全部要求都满足，才能说对应配置的整车闭环通过。

~~~bash
./build/traybot check --height-mm 780 --mode linear_density
./build/traybot test --stage M1 --headless --height-mm 830
./build/traybot test --stage M2 --headless
./build/traybot test --stage M3 --headless --controller classical --tray-mode closed_loop --seed 0
./build/traybot test --stage M3 --headless --compare
./build/traybot test --stage M3 --headless --dt-ms 0.5
./build/traybot test --stage M3 --headless --stress
./build/traybot test --stage M4 --headless --seed-range 0:19
./build/traybot sweep --headless --all-heights --both-modes
./build/traybot bench --headless --speed unlimited
./build-ui/traybot bench
bash tools/benchmarks.sh run/my-performance --impact
python3 tools/performance.py run/my-performance
~~~

M3 默认检查 0.3 和 1.2 m/s。`--compare` 增加水平托盘、前馈、半步长与共同窗口的对照。`--stress` 单列压力工况。可以分别传 `--drop 0.1`、`--edge-error 0.1`、`--jitter-ms 5` 或 `--latency-ms 10`。M4 由种子决定每局延迟。`--reuse-k` 用于对照复用 830 mm 固定质量增益的效果。

- 完整 V1 批测用 `bash tools/acceptance.sh run/my-tests`，含丢帧负对照、十种构型、半步长和重新积分，预留约 7 GiB。
- 测窗口性能时避免同时运行其他高负载程序。`tools/benchmarks.sh` 依次跑两版的平地和 8° 坡道，`--impact` 增加 3 m/s 左轮过 40 mm 凹坑。`tools/performance.py` 给出耗时、最低滑动秒帧数、回放和 MPC 状态。

### 单独检查 V2

[线性 MPC](MPC.md)预测 40 步，沿用 V1 的 500 Hz 内环。可分别测试直行、转弯、急停和 S 弯。

~~~bash
./build/traybot test --stage M3 --headless --controller mpc --maneuver straight
./build/traybot test --stage M3 --headless --controller mpc --maneuver turn
./build/traybot test --stage M3 --headless --controller mpc --maneuver brake
./build/traybot test --stage M3 --headless --controller mpc --maneuver slalom
./build-ui/traybot demo --controller mpc
bash tools/mpc-acceptance.sh run/my-mpc
~~~

批量验收默认用 D250 对比 V1 和 V2。要用原车对比 V1 和 V2.1，运行 `HARDWARE=base MPC=mpc21 bash tools/mpc-acceptance.sh run/my-base-mpc21`。回放自动读取原记录中的车型。
