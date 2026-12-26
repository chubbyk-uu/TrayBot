# TrayBot

一辆两轮自平衡车，头顶一只托盘，盘里放着一颗能自由滚动的小球。起步时车身要前倾，过弯时球会往外滚，托盘一动又会反过来影响车身。**车能不能跟上速度和转向指令，同时把球稳在盘心附近？**

TrayBot 用 MuJoCo 模拟这辆车。控制器通过两组红外光幕估计球在哪里。我们让经典反馈、模型预测控制（MPC）和强化学习在同一台车上跑同一条路，从平地起步一路测到单轮撞上台阶。

![V2 驶过 8° 坡道和连续颠簸，右侧显示球距、车速、姿态和力矩](TrayBot-C/docs/route.png)

## 先看车跑一趟

在 Ubuntu 24.04 x86_64 上安装好 Git，打开终端。Windows 用户可以在 WSL2 里用同版本的 Ubuntu。下面的脚本会用 `sudo apt-get` 安装依赖，下载 MuJoCo 4.2.0，编译并测试无窗口版和桌面版。桌面版需要支持硬件加速的图形环境。

~~~bash
git clone https://github.com/chubbyk-uu/TrayBot.git
cd TrayBot
bash restore.sh --apt --gui
cd TrayBot-C
./build-ui/traybot demo --controller mpc21 --terrain route --grade-deg 8
~~~

车会自动起步、上下坡并停车。按空格暂停，按数字 1～6 换视角，按 F1 看操作说明，Esc 退出。想自己开，在 `TrayBot-C/` 运行下面的命令，用 W / S 前进和倒车，A / D 转向。接了手柄就把 `keyboard` 换成 `gamepad`。

~~~bash
./build-ui/traybot drive --controller mpc21 --terrain arena --input keyboard
~~~

没有图形界面时，在仓库根目录用 `bash restore.sh --apt` 构建，再进 `TrayBot-C/` 跑下面这条混合路。终端会给出结果和记录目录，里面的 `metrics.json` 记录了球距、速度误差和通过情况。

~~~bash
./build/traybot road --headless --controller mpc21 --terrain route --grade-deg 12 \
  --relief-mm 20 --length-m 6 --target-mps 1.2
~~~

## 哪种控制器表现好

**第一次试驾推荐 V2.1（`mpc21`）。** 它在坡道和颠簸路上跟速更准，球也更靠近盘心。省略 `--controller` 时运行 V1（`classical`）。两者默认都用 D250 底盘，轮径 250 mm，每轮连续扭矩上限 8 N·m。

最新一轮把 V2.1 和分开训练底盘、托盘的 V7.6 放到同一批新道路上。下表是各组通过场数。每场都要看车有没有倒、球有没有碰框，还要检查球距、跟速、转向和停车。

| 控制器 | 常规 | 挑战 | 边界 |
|---|---:|---:|---:|
| V2.1 模型预测控制 | 102/104 | 86/104 | 19/32 |
| V7.6 强化学习，行驶与驻车分别控盘 | 96/104 | 62/104 | 9/32 |

V7.6 在平地通过全部 69 场，18 种构型也都能停稳 128 秒。但在挑战组，它跑完却没过的 39 场中，有 36 场跟速误差超标。另有 61 场挑战双方都通过了。按每场球距均方根取平均，V2.1 为 3.82 mm，V7.6 为 10.64 mm。

以上均为仿真结果。V7.6 只验收了一组训练种子，目前通过研究脚本评测。桌面版可以试驾 V1、V2、V2.1 和部分 V4 模型。[查看完整对照和失败原因](TrayBot-C/docs/V76-Accept.md)

## 接着看

| 我想做什么 | 从这里开始 |
|---|---|
| 调镜头、换起点、用手柄或 ROS 2 键盘 | [驾驶指南](TrayBot-C/docs/Driving.md) |
| 手动编译、换机，排查 WSL 显示问题 | [工程手册](TrayBot-C/README.md) · [环境与恢复](TrayBot-C/docs/Restore.md) |
| 看车怎么装，小球怎么测 | [机械与传感器](TrayBot-C/TrayBot-Design.md) · [机构动画](TrayBot-C/TrayBot-Axes.gif) |
| 换路况、跑验收、重放一局 | [测试与回放](TrayBot-C/docs/Testing.md) · [352 场公开测试](TrayBot-C/docs/Course.md) |
| 比较各版算法，复核学习策略 | [路线图](TrayBot-C/Roadmap.md) · [训练环境与模型复核](TrayBot-C/docs/Training.md) |
| 找某份报告、历史命令或最近进展 | [文档目录](TrayBot-C/docs/README.md) · [当前进度](TrayBot-C/STATUS.md) |

只想看早期 V1、V2 的视频和曲线，可以下载[离线报告](https://github.com/chubbyk-uu/TrayBot/releases/download/v2.0.0/TrayBot-V1-V2-Final-Evidence.zip)（约 508 MiB），解压后打开 `打开报告.html`。
