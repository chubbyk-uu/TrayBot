# TrayBot

一辆两轮自平衡车，头顶一只托盘，盘里有颗能自由滚动的小球。车要前倾才能加速，转弯时球会往外滚，托盘猛地一动又会把车身推歪。**怎样才能让车跟手、车身不倒、球也不碰框？**

TrayBot 用 MuJoCo 模拟这辆车。控制器根据车上的传感器和两组红外光幕判断车和球的状态。我们让经典反馈、模型预测控制（MPC）和强化学习在同一辆车上过坡、转弯、急停，也用手柄连续驾驶。

[安装和试驾](#安装和试驾) · [各版做了什么](#各版做了什么) · [两轮车里程碑](TrayBot-C/docs/D250-Milestone.md) · [公开路测](TrayBot-C/Roadmap.md) · [文档目录](TrayBot-C/docs/README.md)

[![同一时刻，左侧是 V2.2 MPC，右侧是分层 SAC。两车驶过左右交替的单轮台阶。](TrayBot-C/docs/d250-drive.jpg)](https://github.com/chubbyk-uu/TrayBot/releases/download/v3.0.0/TrayBot-D250-MPC-vs-SAC.mp4)

[看 38 秒同场视频](https://github.com/chubbyk-uu/TrayBot/releases/download/v3.0.0/TrayBot-D250-MPC-vs-SAC.mp4) · [下载 v3.0.0 权重和逐场数据](https://github.com/chubbyk-uu/TrayBot/releases/tag/v3.0.0) · [自己跑这四组动作](TrayBot-C/reference/d250-demo/README.md)

## 先试哪一台

想看球能多稳，先开 **V2.2 MPC**。想连续打方向、斜着跨过左右高低交替的横坡，再换 **分层 SAC**。两套控制器都能直接试驾，不用自己训练。

| D250 驾驶场，1 ms 仿真 | V2.2 MPC | 分层 SAC |
|---|---:|---:|
| 命令行名称 | `mpc22-448` | `sac-drive` |
| 跑完全程 | 756/800 | **773/800** |
| 其中横坡换边跑完 | 47/72 | **69/72** |
| 跑完且球离盘心最远不超过 100 mm | 731/800 | **734/800** |
| 两车都跑完的 742 场，平均球距 RMS | **7.05 mm** | 9.63 mm |

SAC 的优势集中在横坡换边。看两车都跑完的场次，SAC 更紧跟前进和倒车指令，MPC 转向更准，球更靠近盘心。[完整对照](TrayBot-C/docs/D250-Milestone.md)还列出了碰框、倾角越界、球速和半步长复测。

**这些是仿真成绩。** 手柄实录来自人操作仿真车。回放同一段摇杆输入时，两台车可能走到不同的坡肩。驾驶场 800 场和[公开道路 352 场](TrayBot-C/Roadmap.md#各版本在同一批道路上跑得怎样)分别统计，公开路测的 MPC 基准用 V2.1。

## 安装和试驾

使用 Ubuntu 24.04 x86_64，或 Windows 上的 WSL2 和同版本 Ubuntu。安装 Git 后在终端运行下面的命令。脚本会用 `sudo apt-get` 安装依赖，下载 MuJoCo 4.2.0，编译并测试无窗口版和桌面版。桌面版需要硬件图形加速。

~~~bash
git clone https://github.com/chubbyk-uu/TrayBot.git
cd TrayBot
bash restore.sh --apt --gui
cd TrayBot-C
~~~

### 自己开车

在 `TrayBot-C/` 下任选一条。退出窗口后再换另一台，起点、输入方式和档位保持一致。

~~~bash
./build-ui/traybot drive --hardware d250 --controller mpc22-448 --terrain arena --input keyboard
./build-ui/traybot drive --hardware d250 --controller sac-drive --terrain arena --input keyboard
~~~

- **键盘**用 W / S 前进和倒车，A / D 转向，Tab 或 Shift + Tab 换车道，R 重开。
- **手柄**把 `keyboard` 换成 `gamepad`。左摇杆开车，右摇杆调视角，LB / RB 换车道。默认标准档，想试运动档就在命令末尾加 `--drive-profile sport`。
- **看清小球**可按数字 5 切到机头特写。空格暂停，句号单步，F1 看键位，Esc 退出。[驾驶指南](TrayBot-C/docs/Driving.md)还介绍了 ROS 2 键盘、录制和手柄连接。

### 让车自己跑

第一条在窗口里看车自动上下坡，第二条在终端跑一段 12° 混合路。只需要无窗口版时，在仓库根目录执行 `bash restore.sh --apt`，然后进入 `TrayBot-C/` 运行第二条。

~~~bash
./build-ui/traybot demo --controller mpc21 --terrain route --grade-deg 8
./build/traybot road --headless --controller mpc21 --terrain route --grade-deg 12 \
  --relief-mm 20 --length-m 6 --target-mps 1.2
~~~

默认车辆为 D250，轮径 250 mm，离地 100 mm，左右轮各限 8 N·m，云台每轴限 4 N·m。省略 `--controller` 仍运行 V1。上面的两套试驾控制器用于 `drive`，自动路测用 `mpc21`。运行结束后可在输出目录查看 `metrics.json`，或[重放同一局](TrayBot-C/docs/Testing.md)。

## 各版做了什么

| 版本 | 试过的办法 | 得到的结果 |
|---|---|---|
| [V1](TrayBot-C/docs/Validation.md) | 经典反馈控制车身和托盘 | 车能独立保持平衡，给后续版本提供了对照 |
| [V2](TrayBot-C/docs/MPC.md) | 用 MPC 预测未来 40 步 | 在同一组常规路面上，球距 RMS 从 5.25 降到 4.36 mm |
| [V2.1](TrayBot-C/docs/V21.md) | 加入托盘惯性测量和冲击恢复 | 常规球距降到 2.71 mm，保留作道路基准 |
| [V2.2](TrayBot-C/docs/V22-WorldRoll.md) | 车身横滚时，让托盘单独保持世界系姿态 | 448 用于日常驾驶，[FAST](TrayBot-C/docs/V22-Fast.md) 可更快起停 |
| [V3-D](TrayBot-C/docs/V3-D.md) | 用 PPO 给 MPC 补一点力矩 | 同一份策略只在需要时介入，公开挑战从 119 场提高到 137 场 |
| [V4](TrayBot-C/docs/V4-E6.md) · [V4.1](TrayBot-C/docs/V41-Dual.md) | 学专家开车，再比较模仿学习和 PPO 微调 | DAgger 在挑战组过了 138/156。手柄试驾又暴露出停车微抖 |
| [V5](TrayBot-C/docs/V5.md) | 让强化学习调整 MPC 的目标 | 6 份模型和 V2.1 通过了相同的 69/96 场开发测试 |
| [V6](TrayBot-C/docs/V6.md) · [V6.1](TrayBot-C/docs/V61.md) | 用神经网络接替 MPC 外环，保留底层平衡 | 省去在线求解，V6.1 通过 134/156 场公开挑战 |
| [V7](TrayBot-C/docs/V7-7.md) · [V7.5](TrayBot-C/docs/V75-Summary.md) | PPO 从零学平衡、跟速和稳球 | 改用世界系云台后，平地和高速转弯明显改善 |
| [V7.6](TrayBot-C/docs/V76-Accept.md) | 分开练底盘和托盘，停车后切换分支 | 18 种构型都能长时间停稳，上下坡仍有跟速偏差 |
| [V8](TrayBot-C/docs/V8-Chassis.md) | 同课程、同预算比较 PPO 和 SAC | 首轮 SAC 上坡更准，PPO 下坡更准。后续单独检查了坡停和手柄驾驶 |
| [RL-1 底盘](TrayBot-C/docs/RL1-Chassis.md) · [RL-2R3 托盘](TrayBot-C/docs/RL2-Tray.md) | SAC 练连续操纵，用球速估算还要滚多远 | 横坡换边时更早刹球，开放 `sac-drive` 试驾 |

[路线图](TrayBot-C/Roadmap.md)放完整的公开成绩和同批盲测对照。[实验档案](TrayBot-C/docs/archive/README.md)保留中间模型、没采用的方案和失败原因。各轮盲测的路线不同，只在同一批内比较。

## 从哪里继续

- [机构动画](TrayBot-C/TrayBot-Axes.gif) · [车和托盘的设计](TrayBot-C/TrayBot-Design.md) · [传感器与运行时序](TrayBot-C/Runtime.md)
- [工程手册](TrayBot-C/README.md) · [换机与恢复](TrayBot-C/docs/Restore.md) · [训练和复核](TrayBot-C/docs/Training.md)
- [当前进度](TrayBot-C/STATUS.md) · [文档目录](TrayBot-C/docs/README.md) · [历次交接](TrayBot-C/docs/archive/status/README.md)

只想看早期 V1、V2 的视频和曲线，可以下载[离线报告](https://github.com/chubbyk-uu/TrayBot/releases/download/v2.0.0/TrayBot-V1-V2-Final-Evidence.zip)（约 508 MiB），解压后打开 `打开报告.html`。
