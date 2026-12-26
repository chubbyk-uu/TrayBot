# TrayBot

一辆两轮自平衡车，头顶一个能前后、左右倾斜的托盘。车要按指令加速、转弯、上下坡，还要把一颗自由滚动的小球稳在盘心附近。难点在于车身一晃，球就会滚。托盘倾斜去接球，又会反过来影响车身平衡。

![V2 驶过 8° 坡道和连续颠簸，右侧显示球距、车速、姿态和力矩](TrayBot-C/docs/route.png)

## 先看一趟演示

在 Ubuntu 24.04 x86_64 或对应的 WSL2 上安装 Git，然后运行下面的命令。第一次构建会通过 `sudo apt-get` 安装系统依赖，下载 MuJoCo 4.2.0，编译并测试无窗口版和桌面版。

~~~bash
git clone https://github.com/chubbyk-uu/TrayBot.git
cd TrayBot
bash restore.sh --apt --gui
cd TrayBot-C
./build-ui/traybot demo --controller mpc21 --terrain route --grade-deg 8
~~~

车会从静止起步，上坡越坎，驶过沟槽和凹坑，再下坡停车。按空格暂停，用数字键 1～6 切换视角。桌面版需要支持 OpenGL 的 GPU。WSLg 的驱动设置见[换机与存储](TrayBot-C/docs/Restore.md)。

只跑仿真时，在仓库根目录执行 `bash restore.sh --apt` 即可。下面这条路线用来观察车轮过槽时托盘能否跟上车身的动作。进入 `TrayBot-C/` 后运行，结果在 `run/my-route/metrics.json`，重跑时请换一个输出目录。

~~~bash
./build/traybot road --headless --controller mpc21 --stabilization recovery \
  --terrain route --target-mps 1.2 --side both --relief-mm 20 --length-m 6 \
  --grade-deg 12 --out run/my-route
~~~

## 自己开一圈

在 `TrayBot-C/` 下，手柄和键盘任选一种。手柄示例从坡道起步，键盘示例从场地中心出发。

~~~bash
./build-ui/traybot drive --controller mpc21 --terrain arena --input gamepad --drive-profile sport --spawn slope
./build-ui/traybot drive --controller mpc21 --terrain arena --input keyboard
~~~

想体验神经网络驾驶，可以在同一场地试 [V4.1 驻车修正版](TrayBot-C/docs/V41-Idle.md)。原生程序直接读取仓库里的冻结权重，试驾无需安装训练环境。

~~~bash
./build-ui/traybot drive --controller dagger41-quiet --hardware d250 --terrain arena --input gamepad
~~~

用同一段飞智手柄实录复测，停车后云台横滚角 RMS 从 0.314° 降到 0.046°，球距 RMS 从 1.40 mm 变为 1.46 mm。把控制器换成 `dagger41` 可复测原版。两种手柄同时挂在 WSL 下时，参见[设备选择说明](TrayBot-C/README.md#v41-手柄试驾)。

| 操作 | 手柄 | 键盘和鼠标 |
|---|---|---|
| 驾驶 | 左摇杆 | WASD |
| 转动镜头、调整远近 | 右摇杆、LT 拉远、RT 拉近 | 鼠标拖动、滚轮 |
| 切换视角 | Y，按下右摇杆恢复跟随 | 1～6 |
| 换起点、重新开始 | LB 或 RB，A 重开 | Shift + Tab 或 Tab，R 重开 |

按 F1 查看按键。想练快速转向，可以加 `--drive-profile sport`。直行和原地转向的指令上限会从 1.2 m/s、0.6 rad/s 提到 1.9 m/s、2.0 rad/s。行驶中可用的转向速度还取决于车速和加减速状态。详见[驾驶场地图和 11 个起点](TrayBot-C/docs/V21.md)。

## 怎么比较不同控制方法

[352 场同场对照](TrayBot-C/docs/Course.md)把常规驾驶、挑战工况和边界探索分开计分。V1、V2、V2.1 在常规组都通过 154/156 场，小球离盘心的均方根距离分别为 5.25、4.36、2.71 mm。在这三个传统方案中，挑战组由 V2.1 通过最多，边界组则是 V1。

给 V2.1 叠加残差 PPO 后，策略在正常加速时也会干预，导致入段速度偏低。[冻结权重的门控实验](TrayBot-C/docs/V3-D.md)在运动突变时加强干预，挑战组从原残差的 119 场提高到 137 场，超过 V2.1 的 134 场。另抽 120 场，门控和 V2.1 各过 101 场。驾驶演示继续用 V2.1。

在 i7-13700F 和 RTX 5080 上，优化后的残差训练每秒能处理约 1.61 万个 100 Hz 决策步或 2.72 万个 200 Hz 决策步。[训练速度报告](TrayBot-C/docs/TrainingSpeed.md)给出了显卡占用、逐批记录和复测方法。

[V4 端到端学生](TrayBot-C/docs/archive/v4/V4-E25G.md)已经能以 200 Hz 独立控制四路电机。在 D250 仿真中，冻结学生在开发组通过 44/48，追加组通过 91/96。[小规模 PPO 微调](TrayBot-C/docs/archive/v4/V4-E4.md)未带来稳定收益，保留冻结学生作为基线。默认驾驶配置未变。

[修正版端到端 PPO](TrayBot-C/docs/V4-E4B.md)做了两组各 400 次更新的配对实验。中锚定模型在两档步长下过 43/48、44/48，冻结学生均过 44/48。两种策略各有独立的权重和复测记录。

[E6 六方对照](TrayBot-C/docs/V4-E6.md)比较了经典反馈、MPC、冲击恢复、门控残差、模仿学习和 PPO。留出挑战组 V3-D 过 91/104，V2.1 和 DAgger 各过 90/104，PPO 过 89/104。详见[按路况和存活时间拆分的成绩](TrayBot-C/reference/rl-e6/Tables.md)。

[V4.1 联合训练](TrayBot-C/docs/V41.md)让三份模型都跑满了 48 条新驾驶指令。运动档仍容易跟不上指令，小规模 PPO 微调也没有提高开发集通过数。[V5](TrayBot-C/docs/V5.md)让强化学习在上游调节 MPC。六份模型在 1 ms 步长下与 V2.1 通过了相同的 69/96 场，未进入公开验收。[V6](TrayBot-C/docs/V6.md)用学习外环替换 MPC，在独立道路上接近 V2.1 的通过数，稳球精度仍有差距。[V6.1](TrayBot-C/docs/V61.md)增加历史和连续驾驶训练，驻车漂移降到 0.6 mm 以内，50 Hz 仍有两份模型在手柄实录回放中驶出场地。

[V7 从零训练](TrayBot-C/docs/V7-7.md)只保留单电机伺服。三份策略在新常规组过 102～103/104，挑战组过 61～67/104。高速转弯跟不上指令，驾驶场手柄实录回放均碰框。后续方向见[算法计划](TrayBot-C/docs/FutureAlgorithms.md)。

[V7.5.3 驻车标定版](TrayBot-C/docs/archive/v75/V753.md)用机身 IMU 补偿云台姿态。单种子仿真中，1 ms 和 0.5 ms 两档步长都通过了 30 场整车联动、13 场急停和 26 场双向 S 弯。128 秒驻车净位移分别为 1.71 和 1.72 mm。这个成绩包含训练后的驻车标定，[未经标定的 PPO](TrayBot-C/docs/archive/v75/V752.md)仍未通过驻车。

[V7.5 道路对照与复测](TrayBot-C/docs/V75-Summary.md)保留了每轮的通过和失分记录。最终候选 F 融合了两份冻结策略，开发道路两档均过 32/48，另抽 96 场分别过 64、63 场。运动档仍为 0/4，驾驶场实录回放仍会碰框。

## 为什么选 D250

现在默认用直径 250 mm 的车轮，离地间隙 100 mm，左右轮各能连续输出至多 8 N·m。上面的命令用 `--controller mpc21` 选择 V2.1 控制器。省略控制器参数会使用 V1。

在选择底盘时使用的历史清单上，D250 用 V2.1 **通过 2,383 / 2,619 场（90.99%）**。其中常规组 567 场全部通过。算上极限和诊断工况，还有 236 场没过，其中 25 场碰框，60 场倾角越界。通过率只适用于这份仿真清单，实车还没验证。

[旧版底盘对照](TrayBot-C/docs/Chassis.md)中，原车通过 2,179 场，D250 八牛米版通过 2,385 场。后来修正了半步长下的光幕交付时刻，并拆分了传感器的随机序列。[复测记录](TrayBot-C/docs/ReviewFixes.md)解释了哪些结果受到影响。[后续复查](TrayBot-C/docs/AuditFollowup.md)记录了各项修复、控制对照和 WSLg 长测结果。

车轮力矩加大后，车身纠偏更快，球有时反而离盘心更远。在 16 条 1.2 m/s 的混合路线上，把每轮上限从 6 提到 8 N·m，球距均方根（RMS）的平均值从 3.87 增到 4.55 mm。单独调快云台后又增到 4.74 mm，所以保留了原来的云台参数。可以看[过槽时的车身、托盘和小球曲线](TrayBot-C/docs/Torque.md)，也可以用 `--wheel-nm 6` 或 `--wheel-nm 7` 自己对照。

## V2.2 试验进展

这轮试验用同一辆 D250、同一套速度指令和评分标准，比较车轮受冲击后怎样恢复车速，以及托盘能否同时稳住球。下表的球距取 16 条 1.2 m/s 混合路线的逐场 RMS 均值，越小越好。

| 控制方案 | 原清单通过 / 2,619 | 新随机工况通过 / 960 | 混合路球距 |
|---|---:|---:|---:|
| V2.1 | 2,383 | 719 | 4.55 mm |
| V2.2 轮端优化 | **2,399** | 736 | 4.91 mm |
| V2.2 轮端优化与云台前馈联用 | 2,394 | 736 | **4.53 mm** |

轮端优化在原清单上达到 **91.60%**，离 93% 还差 37 场。加入云台前馈后，混合路上球更靠近盘心，但原清单少过了 5 场。两批新随机工况中，两个方案都提高了通过率，稳球精度的改善仍不稳定。运行 `--controller mpc21` 仍使用 V2.1。要试 V2.2，请看[单条路线对照](TrayBot-C/README.md#在同一条路上对比-v21-和-v22)和[完整试验记录](TrayBot-C/docs/WheelAllocation.md)。

## 复现早期结果

`--hardware base` 可以切回原车。下面是原车在三个控制器下的成绩，球距指沿盘面量出的球心到盘心的距离，越小越好。

| 指标 | V1 · `classical` | V2 · `mpc` | V2.1 · `mpc21` |
|---|---:|---:|---:|
| 平地标称球距 RMS | 3.31 mm | 2.78 mm | 1.63 mm |
| 平地标称球距峰值 | 8.78 mm | 8.70 mm | 5.49 mm |
| 1.2 m/s 连续坡道过障段 RMS 均值 | 9.81 mm | 7.12 mm | 4.77 mm |
| 常规与交叉路测 | 567 / 567 | 567 / 567 | 567 / 567 |
| 启用冲击恢复，含极限与重复诊断 | 2,174 / 2,619 | 2,162 / 2,619 | 2,179 / 2,619 |

Git 中有 V1、V2 共 10,476 场仿真的[逐局索引](TrayBot-C/reference/road-cases.tsv)。例如，在 `TrayBot-C/` 下运行以下命令，可以按原车配置重算一场 V2 路测，核对模型、逐帧回放和评分，再打开动画。

~~~bash
python3 tools/reproduce.py run delivery/routes/v2/route-10-both-v1.2-l6-g8 --out run/original-v2
./build-ui/traybot replay --run run/original-v2/trial
~~~

只看历史视频和图表，可以下载 [V1、V2 离线报告](https://github.com/chubbyk-uu/TrayBot/releases/download/v2.0.0/TrayBot-V1-V2-Final-Evidence.zip)（约 508 MiB），解压后打开 `打开报告.html`。编译和仿真都可以跳过这次下载。

## 继续阅读

| 想了解什么 | 文档 |
|---|---|
| 构建、运行、手柄和镜头设置 | [工程手册](TrayBot-C/README.md) · [换机、批量复验和磁盘清理](TrayBot-C/docs/Restore.md) |
| 机构、传感器和控制周期 | [机械方案](TrayBot-C/TrayBot-Design.md) · [运行方案](TrayBot-C/Runtime.md) |
| 预测控制、坡道和颠簸测试 | [V2 预测控制](TrayBot-C/docs/MPC.md) · [道路试验](TrayBot-C/docs/Roads.md) |
| 残差策略学到了什么 | [奖励与动作通道](TrayBot-C/docs/V3-C2.md) · [干预时机](TrayBot-C/docs/V3-D.md) · [训练吞吐量](TrayBot-C/docs/TrainingSpeed.md) |
| 轮径、离地间隙和驱动力矩 | [三款底盘对照](TrayBot-C/docs/Chassis.md) · [三档力矩与托盘响应](TrayBot-C/docs/Torque.md) |
| 怎么判断车轮离地、车身倾斜后能否自救 | [逐轮离地诊断](TrayBot-C/docs/WheelContact.md) · [冲击试验](TrayBot-C/docs/ImpactStudy.md) |
| 各阶段的测试结果和命令 | [验收报告](TrayBot-C/docs/Validation.md) · [实验记录](TrayBot-C/STATUS.md) |
