# V7.6 纯 PPO 自由球对照

> 本文记录单个训练阶段。行驶与驻车组合的最终表现见 [V7.6 同场验收](V76-Accept.md)。

**保留原版 2a 作动态对照，到此结束本轮训练。** 继续练托盘和同时微调底盘都没能稳定多过一条道路。冻结组在 1 ms 多过的混合路，半步长复测就丢了。联合组减轻了一部分制动球偏，却在 18 种构型上都出现了驻车位移超标。没有一份策略同时通过平地、站立抗扰和驻车要求。

## 同场结果

D250，单轮 8 N·m，云台每轴 4 N·m。下表每个单元格按 1 ms 和 0.5 ms 排列，相同结果只写一次。球距按固定 30 场逐场算 RMS 后取平均，单位 mm。所有学习策略均用预先指定的末批 EMA，关闭探索。V2.1 用 MPC 加恢复控制。本轮只给 V2.1 复测了平地动作和开发道路。

| 策略 | 平地动作 /69 | 开发道路 /48 | 固定 30 场球距 | 站立抗扰 /24 | 128 秒驻车 /18 |
|---|---:|---:|---:|---:|---:|
| V2.1 | 69 | 36 | 3.38 / 3.39 | — | — |
| 原版 2a | 69 | 31 | 9.20 / 9.18 | 24 | 5 |
| 2a-R 缩小驻车探索 | 69 | 30 | 13.24 / 13.25 | 24 | 15 |
| 2b 只练托盘上路 | 69 | 31 | 10.85 / 10.83 | 24 | 4 |
| [A 冻结底盘续训](../reference/rl-v76/pure/tray-frozen/) | 60 | 32 / 31 | 18.27 / 18.23 | 0 | 14 |
| [B 底盘和托盘联合微调](../reference/rl-v76/pure/tray-joint/) | 64 | 30 | 12.89 / 12.85 | 24 | 0 |

![同场通过数、固定道路稳球误差和纵推跟速误差](../reference/rl-v76/pure/free-results/common.png)

[同场统计](../reference/rl-v76/pure/free-results/common.tsv)和[逐条道路](../reference/rl-v76/pure/free-results/roads.tsv)保留了提前终止。各组同时完赛的道路有 40 / 41 场，同时通过的有 30 场。除 2a-R 主步长完赛 40 场外，其余都完赛 41 场。四次纵向冲量，2a 的平均速度 MAE 为 0.1895 m/s，优于 V2.1 的 0.2274 m/s。两者都没有一场达到 0.10 m/s。这个单种子结果只适用于当前配方和开发集。

### 哪些地方真的变了

- **道路。** 相对 2b，A 只救回了主步长的混合路 035。速度 MAE 为 0.098713 / 0.100038 m/s，按原始值评分。B 两档都丢了沟槽 005，球距峰值从 77.52 / 90.46 增至 136.16 / 109.01 mm。与 V7.5-F 相比，A 两档都多过 005、少过上坡 018，半步长还少过 035。B 两档都少过 018 和 035。
- **平地。** A 的 M3、急停、双向 S 弯分别为 26/30、10/13、24/26，B 为 27/30、11/13、26/26。所有新增失分都涉及球距，峰值集中在 12.4～13.1 秒。两组都保住标准档 20/20、再起步 6/6、双向受推回位 2/2 和飞智平地回放。运动档 A 为 0/4，B 为 1/4，B 的 90 秒长回放在 26.445 / 26.411 秒碰框。飞智驾驶场两组都没达标，B 半步长在 20.8125 秒碰框。
- **驻车。** A 的 24 场抗扰全都站满了 10 秒，主步长球距 RMS 为 10.43～12.23 mm，全部超过 10 mm。830 mm 固定质量车末 24 秒的[球位均值](../reference/rl-v76/pure/free-results/park-ball-mm.tsv)沿纵向偏了 −10.81 mm。B 的 18 种车净位移为 14.39～33.00 / 14.13～32.76 mm，全部超过 10 mm。[830 mm 主车](../reference/rl-v76/pure/tray-joint/idle.tsv)第 8 秒已经移了 22.29 mm，第 128 秒为 22.62 mm，主要偏移发生在开头。A、B 末 24 秒主车俯仰标准差均低于 0.20°，横滚仍有 0.399°、0.224°。

### 继续训练为什么不划算

相对 2b，两档下 A 的固定 30 场球距 RMS 全部升高，B 各有 29 场升高。[分段重放](../reference/rl-v76/pure/free-results/windows.tsv)显示，主步长制动段合并 RMS 从 17.89 mm 升到 23.71、22.31 mm。其余时段从 7.89 mm 升到 16.63、8.62 mm。A 的退步已经扩展到日常巡航。

3 m/s 急停的[实测峰值](../reference/rl-v76/pure/free-results/phases.tsv)从 87.15 升至 124.59、111.70 mm，制动段轮端和云台均未饱和。对[同一份 2a 历史](../reference/rl-v76/pure/free-results/brake-plane.tsv)，12～12.6 秒平均俯仰目标从 2a 的 −11.46° 变为 2b 的 −10.53°、A 的 −10.05°、B 的 −9.86°。[原训练奖励](../reference/rl-v76/pure/free-results/brake-reward.tsv)在这条急停的制动段也降低了。可以确认策略给出的制动倾角减小，单凭这组实验无法区分课程比例、探索和参数更新各自的贡献。

两组各 2,450 批，合计 30,105,600 步。两进程共享 24 个逻辑核和一张 RTX 5080，同时训练分别用时 1,240.47、1,340.17 秒，不能相加当作等待时间。A 的托盘更新遇到 262 批减半，B 的底盘和托盘分别为 49、336 批，均无整步拒绝。起始概率比最大误差 0.0001712，低于 0.0002。两组末批从归档独立加载，各 772 行复测逐字节一致。保留原默认控制器，不扩种子，不进入公开 352 场或新盲测。

## 2b 与配对训练记录

**2b 没有多过一场，主要退步在制动。** [末批权重与双步长逐场记录](../reference/rl-v76/pure/tray-road/)来自单种子 MuJoCo 仿真。2a 的所有道路得失都保留，固定 30 场球距 RMS 却升高了约 18%。2a 仍是动态对照。2b 只作为下一步同起点实验模型，驻车仍未通过。

## 第 1,700 批实测

| 项目 | 原版 2a | 2b |
|---|---:|---:|
| 平地动作、站立抗扰、标准档，两步长相同 | 69/69、24/24、20/20 | 69/69、24/24、20/20 |
| 再起步、双向轻推、运动档，两步长相同 | 6/6、2/2、0/4 | 6/6、2/2、0/4 |
| 道路通过、完赛，两步长相同 | 31/48、41/48 | 31/48、41/48 |
| 固定 30 场球距 RMS，mm | 9.20 / 9.18 | 10.85 / 10.83 |
| 固定 30 场速度 MAE，m/s | 0.01858 / 0.01889 | 0.01796 / 0.01810 |
| 3 m/s 十车球距 RMS，mm | 13.09 / 13.11 | 17.91 / 17.92 |
| 18 构型 128 秒驻车 | 5/18、5/18 | 4/18、4/18 |
| 驻车最差净位移，mm | 2.86 / 2.91 | 3.41 / 3.18 |
| 830 mm 末 24 秒俯仰，° | 0.401 / 0.400 | 0.367 / 0.368 |
| 同一时段横滚，° | 0.440 / 0.429 | 0.292 / 0.294 |

两列内先列 1 ms，后列 0.5 ms。[逐场配对](../reference/rl-v76/pure/tray-road/vs-2a.tsv)中，驻车救回 630 mm 等线密度，丢了 980 和 1030 mm 固定质量。1 ms 标准档球距 RMS 从 10.59 降到 9.30 mm。飞智驾驶场峰值从 149.47 降到 144.7 mm，仍未通过。未接实体手柄。第 1,500 批驻车曾过 17/18，末批回落到 4/18，未回选。

### 球偏出现在哪一段

[固定 30 场分段积分](../reference/rl-v76/pure/tray-road/windows-road.tsv)按共同有效拍合并再开方，和上表先逐场开方再平均的定义不同。1 ms 下 23 场球距 RMS 变大，0.5 ms 下 24 场变大。11～15 秒减速段合并 RMS 从 11.78 / 11.75 增至 17.89 / 17.90 mm，主步长两组这段云台均未饱和。其余时段合计从 8.61 / 8.59 降到 7.89 / 7.85 mm。全程评分保持原样。

3 m/s 急停峰值从 53.44 涨到第 1,000 批的 108.12 mm，末批回到 87.15 mm。正式急停用平坦高度场，训练平地用无限平面。在无限平面复跑对应峰值 53.93、107.08、87.03 mm，采样和复测程序的目标角、速度逐拍一致。固定原版 2a 的同一制动历史，11.4～12.0 秒第 1,000 批网络给的世界系俯仰目标比原版平均高 1.39°，末批高 0.78°。[同输入回算](../reference/rl-v76/pure/tray-road/brake-plane.tsv)表明两版在相同观测下给出的目标已不同，不能仅归因于地面接触差异。该诊断不能单独解释学习过程为何产生偏移。

2b 训练 10,444,800 拍，用时 612.79 秒，累计采样 526.39 秒、更新 63.88 秒，其余含切场与统计。接受 20,335 步，201 批减半，0 次撤销，最大起始概率比误差 9.49e-5。十构型实际高速转向各 16～32 局。另起进程复测 EMA 与原始末批 772 行一致。

## 训练前选择

[原版 2a](V76-Tray.md) 的自由球道路通过 31/48，完赛 41 场。[2a-R](archive/v76/V76-Tray-R.md) 驻车多过了十种构型，但共同通过的 30 场道路球距 RMS 逐场升高。本次以原版 2a 末批 EMA 续训，保留两版对照。原版仅有 5/18 构型通过驻车，带着这个问题做道路实验，正式门槛不变。

把 48 条开发道路与同底盘固定球随动盘逐场配对，双步长都只有两项得失。自由球救回沟槽 005，台阶 015 的球距峰值却超出 100 mm。10 场自由球完赛失分里有 9 场速度超标，固定球随动盘在这 9 场也速度超标。托盘反作用能改变底盘运动，单练托盘能否补足跟速仍要看实测。

## 先核对起点

使用 D250、自由球、原指令和原评分。复跑 2a 双步长的水平目标、末批 EMA、原始末批，共 1,158 行评分与归档逐字节相同。冻结的底盘为联合课程第 9,750 批 EMA，托盘为原版 2a 第 3,200 批 EMA。两份文件均核对 SHA-256。训练中不读开发轨迹、公开清单或盲测清单。

用独立流 9 的满难度 240 个初态，固定噪声抽样，分别看首局前 16 秒。原版末批使用的俯仰、横滚探索标准差为 0.0239914、0.0352823。下表是仿真短测，每组只有 6 路纯驻车。道路包括单项、组合和驾驶场。各行相同的 122 路入段数不保证具体条目相同。

| 续训探索倍率 | 驻车目标变化超过 0.004 rad | 道路提前结束 / 132 | 入段 | 道路平均球距 RMS，mm |
|---|---:|---:|---:|---:|
| 关探索 | 12.9% | 18 | 122 | 16.73 |
| 1/2 | 76.1% | 17 | 122 | 16.80 |
| 1 | 92.7% | 19 | 122 | 17.21 |

选择全局半幅起步，两轴继续独立学习，不沿用 2a-R 的驻车五倍收缩。短测只能说明初始扰动，不能预言收敛。初次 51 批短测按平地初始学习率的 1/3 设峰值，解冻首批只接受两步就触发驾驶组 KL 回退。按探索幅度同比缩小学习率，峰值取 1.67e-5。两次预检都不向正式训练传入参数或优化器。

## 2b 固定预算与判读

- 训练种子 1663000000，课程流 0，1,700 批，每批 48 路各 128 拍。每 50 批换场并截断，前 50 批只预热新 Critic。第 51 批起托盘学习率从峰值的 1/3 升至第 100 批的峰值，随后线性降至峰值的 1/8。底盘无探索、无梯度。保持 2a 网络、奖励、传感和执行器时序，关探索取末批 EMA。
- 沿用七类道路配额，难度从 0.4 起，第 501 批起满难度。平地脚本每种动作每周期留三路做 2.95～3.15 m/s 高速行驶，十种构型轮换，转向正反交替。保留另三路原有速度抽样。额外八种驻车构型只复测。记录尝试、入段、恢复窗口、提前结束和实际更新。
- 同时看两档步长。期望道路至少 32/48、完赛至少 41 场、固定 30 场球距 RMS 低于 8 mm，另看运动档和飞智驾驶场。研究目标与正式通过分开记。保持原 69 场、站立 24、标准档 20、再起步 6、受推回位 2、18 构型驻车门槛。只要原有平地动作或标准档丢场、出现新增明显失稳或道路整体明显退步，就先停下定位。保留驻车未过的事实。没有明显退步再做等预算对照。

## 复现

在 TrayBot-C 目录使用 traybot 环境和已有的 build-rl。长命令分别记录日志。

~~~bash
export PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export CUBLAS_WORKSPACE_CONFIG=:4096:8
d=$(mktemp -d run/v76-road-tray-XXXXXXXX)
p=reference/rl-v76/pure
python rl/v76tray_eval.py "$p/tray-flat" "$d/baseline" > "$d/baseline.log" 2>&1
cmp <(gzip -cd "$p/tray-flat/scores.tsv.gz") "$d/baseline/scores.tsv"
python rl/v76free_probe.py "$d/probe.tsv" > "$d/probe.log" 2>&1
python -m unittest -v rl/test_v76joint.py rl/test_v76pure*.py rl/test_v76tray.py rl/test_v76free.py > "$d/rltest.log" 2>&1
python -u rl/v76free_train.py "$d/preflight" --smoke > "$d/preflight.log" 2>&1
python -u rl/v76free_train.py "$d/road" > "$d/road.log" 2>&1
python rl/v76tray_eval.py "$d/road/batch-1700" "$d/road-final" > "$d/road-final.log" 2>&1
~~~

### 同场对照

[V2.1 的 234 行原始成绩](../reference/rl-v76/pure/free-mpc.tsv)用 E6 原生入口重跑 69 个平地动作和 48 条开发道路。两档的种子、得失、终止原因、球距与三项跟踪误差均已和上次运行核对。固定 30 场取原版 2a 和 V7.5-F 都通过的道路，不随新结果改变。单场 RMS 先按实际轨迹计算，再对各场等权平均。全体完赛与全体通过另列，提前终止的道路仍计入总数。

~~~bash
python rl/v76free_eval.py "$d/mpc.tsv" --mpc > "$d/mpc.log" 2>&1
cmp "$d/mpc.tsv" "$p/free-mpc.tsv"
python rl/v76tray_pairs.py "$d/F" > "$d/F.log" 2>&1
python rl/v76tray_pairs.py "$d/F" --source "$d/road/batch-1700" --scores "$d/road-final/scores.tsv" --out "$d/road-F" > "$d/road-F.log" 2>&1
~~~

联合组用 `v76free_eval.py --joint` 读取配套底盘，禁止误用原冻结底盘。过程诊断加 `--screen`，仅测 1 ms 的 193 场 EMA，不参与权重选择。全量保留两个步长、EMA 和原始末批。正式放行看 `gates.tsv`，其中驻车覆盖 18 种构型。旧表的 `proceed` 只查 830 mm 主项与平地动作。

### 分段回算与归档

~~~bash
python rl/v76free_diagnose.py "$d/road-detail" 2a=$p/tray-flat q500=$d/road/batch-0500 q1000=$d/road/batch-1000 q1500=$d/road/batch-1500 2b=$d/road/batch-1700 > "$d/road-detail.log" 2>&1
python rl/v76free_report.py "$d" road "$d/road-archive" > "$d/road-report.log" 2>&1
python rl/v76free_windows.py "$d/phase-road.tsv" 2a=$p/tray-flat 2b=$d/road-archive > "$d/phase-road.log" 2>&1
python rl/v76free_eval.py "$d/road-replay" --source "$p/tray-road" > "$d/road-replay.log" 2>&1
cmp <(gzip -cd "$p/tray-road/scores.tsv.gz") "$d/road-replay/scores.tsv"
~~~

过程复测用 `python rl/v76free_eval.py "$d/road-q500" --source "$d/road/batch-0500" --screen`，依次换为 1000 和 1500。归档失败片段保留每 50 ms 一帧的轨迹及最后 500 ms 逐毫秒数据。急停另存峰值前后原生轨迹。训练数据与诊断均在仿真中生成。

## Stage 3 等预算分支

2b 的制动段退步，其他时段合并 RMS 有改善，所有道路得失和完赛保持不变，平地驾驶与标准档也没有新增失败。因此保留 2a 作外部对照，只把 2b 当作两臂的共同训练起点。检验联合更新能否缓解制动时的球偏，同时检查驻车和高速跟踪。驻车的正式结论仍为未达标。

两组从同一底盘和 2b 第 1,700 批托盘 EMA 出发，各 2,450 批，种子 1664000000，流 0，满难度道路课程，前 50 批预热相同初始化的 Critic。底盘与托盘都先经过相同的前向和探索。A 组底盘的网络和探索分布全程冻结，B 组从第 51 批同时更新两路。这样可以避免只有联合组在训练中承受轮端噪声。复测时两组都关探索。

两路共享标准化优势，分别计算各自的概率比和裁剪。托盘使用采样时存下的轮端增量和历史，不用新的底盘输出重算。两路分别做回退保护，KL 上限为底盘 0.005、托盘 0.01。初始托盘探索按 2b 末批取 0.0117083 和 0.0175491，沿用 2b 的学习率曲线，底盘峰值取托盘的五分之一。每组一共 15,052,800 个决策步。不按中途成绩选模。

~~~bash
for a in frozen joint; do
    python -u rl/v76free_train.py "$d/pair-$a" --branch "$a" --smoke > "$d/pair-$a.log" 2>&1
done
for f in rollout-1.sha256 rollout-51.sha256 tray-initial.npy batch-0051/ema.npy; do
    cmp "$d/pair-frozen/$f" "$d/pair-joint/$f"
done
for a in frozen joint; do
    python -u rl/v76free_train.py "$d/$a" --branch "$a" > "$d/$a.log" 2>&1
done
~~~

短测采用独立种子 1654100000、流 9。轮端共模和差模探索标准差选用 0.024 和 0.035，给原生与训练端的浮点差异留出余量。联合组首次解冻的起始概率比最大误差为底盘 0.000120、托盘 0.000044，均小于 0.0002。第 1、51 批采样哈希及首次更新后的托盘 EMA 在两组之间逐字节一致。

### 先分清与 MPC 的五场差距

[同底盘固球水平盘](../reference/rl-v76/pure/tray-flat/fixture.tsv.gz)用于定位问题。固球改变了物理耦合，成绩不计入自由球。两档步长下，V2.1 和 2b 都跑完相同的 41 场，V2.1 通过的 36 场覆盖了 2b 的全部 31 场。下表只列差异场，数值取 1 ms。

| 道路 | 固球水平盘 | 2a | 2b | V2.1 | 失分项 |
|---|---:|---:|---:|---:|---|
| 上坡 006 | 0.1270 | 0.1417 | 0.1418 | 0.0831 | 速度 MAE，m/s |
| 上坡 018 | 0.1046 | 0.1146 | 0.1145 | 0.0689 | 速度 MAE，m/s |
| 混合 035 | 0.0762 | 0.1057 | 0.1055 | 0.0848 | 速度 MAE，m/s |
| 混合 047 | 0.1250 | 0.1568 | 0.1592 | 0.0943 | 速度 MAE，m/s |
| 台阶 015 | — | 131.71 | 128.28 | 45.08 | 球距峰值，mm |

两条上坡和混合路 047 在固定球时速度误差就超标。混合路 035 在放开球并启用学习托盘后才超过 0.10 m/s。台阶 015 的主要问题是短时球偏。只看过障稳球会漏掉四场跟速差距。联合训练要同时看这两类误差和原来通过的道路。

### 第 1,000 批的制动退步

[两组中途的 193 场原始评分和制动轨迹](../reference/rl-v76/pure/free-mid/)仅作诊断。1 ms 下 A、B 分别通过平地 56、60 场，全部跑满。新增平地失分均有球距峰值超标。固定 30 场球距 RMS 升至 17.19 和 15.12 mm。驻车分别 17/18 和 1/18。

3 m/s 急停的球距峰值从 2a 的 53.44 mm、2b 的 87.15 mm 增至 A 的 145.55 mm、B 的 129.52 mm。峰值都出现在 12.57～12.60 秒，主要是纵向偏离，轮端和云台在峰值所在窗口都未饱和。给四个托盘网络输入同一份 2a 观测和底盘动作历史，12～12.6 秒的平均世界系俯仰目标依次为 −11.46°、−10.53°、−9.59°、−9.74°。即使底盘始终冻结，托盘策略在这段制动时给的倾角也在减小。

在训练用平面上按 20 ms 一拍回算原奖励，11～15 秒均值依次为 2.801、2.734、2.551、2.585，16 秒全程均值为 3.026、3.024、2.969、2.951。2a 到 2b 的制动退步被其他时段的增益部分抵消。该例使用确定性动作，只说明这条轨迹上的奖励变化，不等同于训练中带探索的折扣回报。

~~~bash
python rl/v76free_eval.py "$d/frozen-q1000" --source "$d/frozen/batch-1000" --screen --workers 8 > "$d/frozen-q1000.log" 2>&1
python rl/v76free_eval.py "$d/joint-q1000" --source "$d/joint/batch-1000" --screen --workers 8 --joint > "$d/joint-q1000.log" 2>&1
python rl/v76free_diagnose.py "$d/mid-reward" 2a=$p/tray-flat 2b=$p/tray-road A1000=$d/frozen/batch-1000 B1000=$d/joint/batch-1000 > "$d/mid-reward.log" 2>&1
~~~

### 复测末批和汇总两组

沿用上文的环境变量。仅复测时直接从仓库归档读取，不必训练。每次使用新的输出目录。

~~~bash
for a in frozen joint; do
    flags=()
    if [[ $a == joint ]]; then flags=(--joint); fi
    (cd "$p/tray-$a" && sha256sum --quiet -c SHA256SUMS)
    python rl/v76free_eval.py "$d/$a-replay" --source "$p/tray-$a" "${flags[@]}" > "$d/$a-replay.log" 2>&1
    cmp <(gzip -cd "$p/tray-$a/scores.tsv.gz") "$d/$a-replay/scores.tsv"
done
models=(2a=$p/tray-flat 2a-R=$p/tray-flat-r 2b=$p/tray-road A=$p/tray-frozen B=$p/tray-joint)
python rl/v76free_compare.py "$p/free-mpc.tsv" "$d/comparison" --branches A B "${models[@]}" > "$d/compare-final.log" 2>&1
python rl/v76free_windows.py "$d/windows.tsv" "${models[@]}" > "$d/windows-final.log" 2>&1
python rl/v76free_diagnose.py "$d/pair-detail" "${models[@]}" > "$d/pair-detail.log" 2>&1
~~~

重新训练后，用以下命令生成两份独立归档。需要先按上文生成 V7.5-F 的回放目录。A 复用联合课程底盘，B 必须加载同批的底盘和托盘。归档内的 `gates.tsv` 检查完整 18 种驻车构型，`summary.tsv` 的旧字段 `proceed` 只看主车驻车和运动项。

~~~bash
for a in frozen joint; do
    flags=()
    if [[ $a == joint ]]; then flags=(--joint); fi
    src="$d/$a/batch-2450"
    python rl/v76free_eval.py "$d/$a-final" --source "$src" "${flags[@]}" > "$d/$a-final.log" 2>&1
    python rl/v76tray_pairs.py "$d/F" --source "$src" --scores "$d/$a-final/scores.tsv" --out "$d/$a-F" "${flags[@]}" > "$d/$a-F.log" 2>&1
    python rl/v76free_report.py "$d" "$a" "$d/$a-archive" > "$d/$a-report.log" 2>&1
done
~~~
