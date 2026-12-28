# TrayBot 工程手册

第一次运行，按[首页](../README.md)里的 `restore.sh` 命令安装。已经编译好，可以直接去[驾驶](docs/Driving.md)、[跑测试和回放](docs/Testing.md)或[复核学习策略](docs/Training.md)。下文命令都在 `TrayBot-C/` 中执行。

## 先认清版本

[两轮 D250 里程碑](docs/D250-Milestone.md)汇总了 800 场驾驶和实际采用的模型。[各版成绩](Roadmap.md)另外列出公开路测。

| 想跑的配置 | 参数 |
|---|---|
| D250，轮径 250 mm，离地 100 mm，每轮最大连续扭矩 8 N·m | 默认，或写 `--hardware d250` |
| D250，每轮上限改为 6 或 7 N·m | `--wheel-nm 6` 或 `--wheel-nm 7` |
| 原车，轮径 220 mm，离地 80 mm，每轮上限 4 N·m | `--hardware base` |
| V1 经典反馈、V2 预测控制、V2.1 带托盘惯性测量的预测控制 | `--controller classical`、`--controller mpc`、`--controller mpc21` |
| V2.2 手动驾驶，常用版和快响应版 | `drive --controller mpc22-448`、`drive --controller mpc22-fast` |
| 纯 SAC，r4-200 底盘和 RL-2R3-700 托盘 | `drive --hardware d250 --controller sac-drive` |

默认底盘是 D250，省略控制器时运行 V1。两轴云台的连续扭矩上限各为 4 N·m。路测通常用 `--hardware d250 --controller mpc21 --stabilization recovery`。`--target-mps` 改变目标车速，`--speed` 只改变仿真运行倍率。旧回放会读取原车型与传感器时序。要复现原车数据，先看[版本与参数](docs/Restore.md#在新机器上复测-d250)。

V4 和 V4.1 的部分模型可以在 D250 上[手动试驾](docs/Driving.md#v41-手柄试驾)。V3 和 V5～V7 的对照由研究脚本运行。具体算法、训练条件和结果见[路线图](Roadmap.md)。

## 按改动验证

按改动影响选下面的检查项。只改文字时，核对链接、参数和命令即可。[验收标准第 6、7 节](TrayBot-Design.md)列出 M0 装配、M1 锁盘固球站立、M2 固定底座稳球、M3 全释放联动、M4 扰动和 M5 演示的要求。离线校核、接口自测和运动示意都不能替代 M3。路测、窗口性能和实体手柄测试分别报告。

| 改了什么 | 需要复测什么 |
|---|---|
| 原生代码 | [重新构建并跑 CTest](#无窗口版)，再跑受影响的[闭环工况](docs/Testing.md#平地验收和性能测试)。 |
| Python 工具 | 运行下方[工具测试](#离线机械校核与绘图)中的 `unittest discover` 命令。 |
| 机械、质量、几何或驱动 | 跑[设计测试和车型校核](#离线机械校核与绘图)中的 `test_design` 和 `tools/check_hardware.py`，包括十组基线和非预设高度 780 mm。 |
| 观测、控制接口或调度 | 编译运行下方的 [C++ 接口自测](#离线机械校核与绘图)，再在原生程序核对时间戳、动作保持、复位和真值隔离。 |
| 控制器或 MPC 预测模型 | 按[同场复测](docs/Testing.md#怎样比较两版控制器)比较受影响的平地和道路。越障要分上下坡、单轮与双轮、上台阶与下台阶，覆盖起伏、凸台、沟槽和凹坑。 |
| 窗口、手柄或镜头 | 在 [`build-ui` 构建并跑 CTest](#桌面版)，打开窗口核对硬件加速、[帧率与实时倍率](docs/Driving.md#连续驾驶与坡道往返)。改手柄操作需接实体手柄验证。设备受限时先做无窗口测试，注明未测项。 |

完整交付前，在干净目录从仓库根目录执行 `bash restore.sh`，含桌面版时加 `--gui`。WSL 时钟回拨和内存增长见[图形与时钟](docs/Driving.md#wsl-图形和时钟)及 [Mesa 排查](docs/Restore.md#wslg-的私有-mesa)。

## 构建

以下是手动构建步骤。若已经运行过 `restore.sh`，改动原生代码后只需重编相应目录并重跑 CTest。下载脚本会核对[依赖包摘要](tools/deps.sh)。以下示例在 Ubuntu 24.04 x86_64 和 WSL2 上使用 GCC 13、C++20 和 CMake 3.22 以上版本。

### 无窗口版

~~~bash
sudo apt-get update
sudo apt-get install build-essential cmake ninja-build libeigen3-dev nlohmann-json3-dev libgtest-dev libssl-dev ca-certificates curl python3 pkg-config
bash tools/deps.sh
export MUJOCO_ROOT="$PWD/.deps/mujoco-4.2.0"
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DMUJOCO_ROOT="$MUJOCO_ROOT" -DTRAYBOT_GUI=OFF -DBUILD_TESTING=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/traybot --help
~~~

系统已有 MuJoCo 4.2.0 原生 SDK 时，把 `MUJOCO_ROOT` 指向它。只编译控制核心和接口测试可在单独的构建目录配置 `-DTRAYBOT_CORE_ONLY=ON`。无窗口程序运行时无需桌面或 Python。

### 桌面版

在同一终端接着运行。没有手柄时可省去 SDL2 开发包并加 `-DTRAYBOT_GAMEPAD=OFF`。

~~~bash
sudo apt-get install libglfw3-dev libgl1-mesa-dev libpng-dev libsdl2-dev fonts-noto-cjk fonts-lato ffmpeg
bash tools/deps.sh --gui
cmake -S . -B build-ui -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DMUJOCO_ROOT="$MUJOCO_ROOT" -DTRAYBOT_GUI=ON -DBUILD_TESTING=ON
cmake --build build-ui --parallel
ctest --test-dir build-ui --output-on-failure
~~~

默认视图用 GPU 渲染，会拒绝常见的软件渲染器。驱动信息写在 `graphics.json`。WSL 下的显卡选择、时钟与内存复测见[驾驶指南](docs/Driving.md#wsl-图形和时钟)。MuJoCo Studio 可以单独打开每局的 `model.xml` 查看装配，运行仿真和控制器无需安装它。

## 离线机械校核与绘图

在 Python 3.12 环境中安装[分析依赖](requirements-analysis.txt)。已有 `traybot` 环境可跳过创建，也可以[使用 venv](docs/Restore.md#离线校核与分析)。

~~~bash
conda create -y -n traybot --override-channels -c conda-forge python=3.12 pip
conda activate traybot
python -m pip install -r requirements-analysis.txt
~~~

下面先编译独立的 C++20 接口示例，再跑设计与工具测试，最后检查五档高度、两种立柱质量模式以及非预设的 780 mm 高度。

~~~bash
mkdir -p run
z=$(mktemp -d run/design-XXXXXXXX)
g++ -std=c++20 -Wall -Wextra -Werror -pedantic reference/smoke.cpp -o "$z/interface-test"
"$z/interface-test"
python -m unittest -v test_design
PYTHONPATH=tools python -m unittest discover -v -s tests -p '*.py'
python check_design.py --all --out "$z/preflight"
python check_design.py --height-mm 780 --mode linear_density --out "$z/h780"
python tools/check_hardware.py --out "$z/hardware"
~~~

离线校核默认使用 D250。重现原车机械参数时给 `check_design.py` 加 `--hardware base`。C++ 测试读取已有的十组基线和独立 780 mm 参考值。`results/` 是只读基线，新的实验都放到 `run/`。要给某次驾驶记录绘图，运行 `python tools/curves.py run/本局目录`。

## 源码和设计资料

| 位置 | 内容 |
|---|---|
| [基础参数](traybot.json)、[几何尺寸](boxes_mm.json)、[车型差异](hardware.json) | 长度、质量、惯量和驱动约束的来源 |
| [头文件](include/tb/) 与 [实现](src/) | 原生仿真、控制、传感器、回放和界面 |
| [控制接口示例](reference/control.hpp) 与 [自测](reference/smoke.cpp) | 独立于 MuJoCo 的输入输出约定 |
| [工具](tools/)、[训练代码](rl/) 与 [测试](tests/) | 批量试验、训练和复核 |
| [归档](reference/) | 清单、模型权重和逐场结果 |
| [原始任务](PROMPT.md)、[机械与验收](TrayBot-Design.md)、[运行方案](Runtime.md) | V1 的设计依据，重现早期实验时注意车型和时序 |

[全部文档](docs/README.md) · [当前进度](STATUS.md) · [历史记录](docs/archive/README.md)
