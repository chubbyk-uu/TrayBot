# TrayBot

两轮自平衡车载着双轴托盘行驶。车轮、车体、托盘和自由滚动的小球在 MuJoCo 中相互施力。V1 使用经典反馈控制，V2 加入模型预测控制。V2.1 加入托盘惯性测量、冲击恢复和自由驾驶场。三个版本都依靠模拟的 IMU、编码器和光幕估计球的位置，在稳球的同时跟踪速度和转向指令。

![V2 在 8° 坡道和连续颠簸上行驶，右侧显示球距、车速、姿态和力矩](TrayBot-C/docs/route.png)

## 换机运行

推荐 Ubuntu 24.04 x86_64 或对应的 WSL2。安装 Git 后即可匿名克隆。下面的命令下载固定版本的依赖，构建并测试无窗口版和桌面版，最后取回离线报告。

~~~bash
git clone https://github.com/chubbyk-uu/TrayBot.git
cd TrayBot
bash restore.sh --apt --gui --reports
cd TrayBot-C
./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8
~~~

- `--apt` 会调用 `sudo apt-get` 安装系统依赖。已有依赖可省略。`--gui` 需要支持 OpenGL 的 GPU，WSLg 上的私有 Mesa 构建方式见[换机与存储说明](TrayBot-C/docs/Restore.md)。
- 只跑无窗口仿真可在仓库根目录执行 `bash restore.sh --apt`。不需要显示器、GPU、Conda 或历史实验数据。
- `--reports` 从 [v2.0.0 Release](https://github.com/chubbyk-uu/TrayBot/releases/tag/v2.0.0) 取回约 508 MiB 的证据包，校验后在根目录生成 `打开报告.html`。不加此项也可重跑全部路测。只看报告可直接下载并解压[离线证据包](https://github.com/chubbyk-uu/TrayBot/releases/download/v2.0.0/TrayBot-V1-V2-Final-Evidence.zip)。

## V2.1 自由驾驶场

在 `TrayBot-C/` 下运行。默认从场地中心出发，下面的手柄命令直接从上下坡车道起步。

```bash
./build-ui/traybot drive --controller mpc21 --terrain arena --input gamepad --drive-profile sport --spawn slope
./build-ui/traybot drive --controller mpc21 --terrain arena --input keyboard
```

60 m × 60 m 的场地有上下坡、横坡、起伏、混合路、不同摩擦区、凸台、凹槽、凹坑、搓板和碎石路。LB / RB 切换起点，A 重开。键盘用 Shift + Tab / Tab 和 R。每次重开都单独记分。参见[驾驶场地图、复测命令和 V2.1 验收记录](TrayBot-C/docs/V21.md)。

## 手柄驾驶

使用主分支的桌面版，在 `TrayBot-C/` 下接入 SDL2 支持的手柄，运行 90 秒 V2 自由驾驶。

~~~bash
./build-ui/traybot drive --controller mpc --input gamepad --drive-profile sport --duration-s 90
~~~

左摇杆驾驶，右摇杆调整视角。LT 拉远，RT 拉近，按下右杆恢复跟随，Y 切换六种视角。按 F1 查看操作提示。没有手柄时可改用 `--input keyboard`，通过 WASD 驾驶，鼠标拖动和滚轮调整镜头。

默认 `standard` 档的直行和原地转向指令上限为 1.2 m/s 和 0.6 rad/s。`sport` 档提高到 1.9 m/s 和 2.0 rad/s，行驶中按车速和加减速状态限制转向。详见[操作说明](TrayBot-C/README.md#窗口操作)和[实体手柄测试](TrayBot-C/docs/Validation.md#实体手柄驾驶)。

## 复原一局

进入 `TrayBot-C/` 后执行。第一个命令查找指定工况，第二个命令使用源码重新计算，比较模型与逐帧回放的 SHA-256、原判定、步数、球距 RMS 和峰值。

~~~bash
python3 tools/reproduce.py list delivery/routes/v2/route-10-both-v1.2-l6-g8
python3 tools/reproduce.py run delivery/routes/v2/route-10-both-v1.2-l6-g8 --out run/my-route
./build-ui/traybot replay --run run/my-route/trial
~~~

Git 保存六批共 10,476 局的[轻量索引](TrayBot-C/reference/road-cases.tsv)、参数生成代码、只读设计基线和验收方法。按需生成的轨迹在 `TrayBot-C/run/`。只需数值核验时可用 `verify` 逐局计算并释放临时文件，见[批量复验](TrayBot-C/docs/Restore.md#批量复验)。

## 结果概览

| 指标 | V1 | V2 | V2.1 |
|---|---:|---:|---:|
| 平地标称球距 RMS | 3.31 mm | 2.78 mm | 1.63 mm |
| 平地标称球距峰值 | 8.78 mm | 8.70 mm | 5.49 mm |
| 1.2 m/s 连续坡道过障段 RMS 均值 | 9.81 mm | 7.12 mm | 4.77 mm |
| 常规与交叉路测 | 567 / 567 | 567 / 567 | 567 / 567 |
| 含极限与重复诊断，启用冲击恢复 | 2,174 / 2,619 | 2,162 / 2,619 | 2,179 / 2,619 |

上表是 MuJoCo 4.2.0 仿真结果。三版合计 7,857 局中有 1,342 局未通过，包含碰框、触地、倾角越界及跟踪超限。3 m/s 单轮撞 10 mm 陡边凸台时 V1 和 V2 都会碰框。V2.1 含极限与诊断的清单通过率为 83.20%，仍未达到 90% 目标。实物接触力与承载能力需另行验证。

V2.1 新增[逐轮离地诊断](TrayBot-C/docs/WheelContact.md)。在 96 局随机台阶和凹槽仿真中，上沿和下沿持续至少 8 ms 的离地事件分别检出 229/229 和 159/160。试验性的力矩补偿在原清单上达到 86.18%，但关闭应急降速后，两版在 480 局随机工况中均通过 316 局。因此保留诊断，沿用原控制律。

## 文档

| 想做什么 | 从这里开始 |
|---|---|
| 安装环境、恢复报告、控制磁盘占用 | [换机与存储](TrayBot-C/docs/Restore.md) |
| 编译、键盘与手柄驾驶、切换视角、无窗口仿真 | [工程手册](TrayBot-C/README.md) |
| 理解机构、坐标、传感器和运行时 | [机械方案](TrayBot-C/TrayBot-Design.md) · [运行方案](TrayBot-C/Runtime.md) |
| 修改控制器、设计坡道和凸台测试 | [V2 预测控制](TrayBot-C/docs/MPC.md) · [道路试验](TrayBot-C/docs/Roads.md) |
| 查看结果、失败边界和复现命令 | [验收报告](TrayBot-C/docs/Validation.md) · [实验记录](TrayBot-C/STATUS.md) |

验收文档中指向 `run/` 的链接供本地恢复报告后使用。主分支用于继续开发，`v2.0.0` 对应原验收源码。
