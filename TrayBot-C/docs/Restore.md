# 换机、复验与存储

## 一台新机器

下面的命令在 Ubuntu 24.04 x86_64 或同版本 WSL2 中执行。优先把工程放在 Linux 文件系统。源码和报告均可通过 HTTPS 匿名下载，无需登录 GitHub。

~~~bash
sudo apt-get update
sudo apt-get install git ca-certificates
git clone https://github.com/chubbyk-uu/TrayBot.git
cd TrayBot
bash restore.sh --apt --gui
~~~

`restore.sh` 默认下载并检查 MuJoCo 4.2.0，配置 Release 构建，验证 `results/` 的 14 个基线文件并执行无窗口 CTest。C++ 运行时独立于 Python 和 Conda。初次安装需要网络，下载遵循当前终端的代理配置。系统依赖与手动构建命令见[工程手册](../README.md#构建)。

| 参数 | 额外操作 |
|---|---|
| `--apt` | 用 apt 安装系统开发包，需 sudo。未指定时不改系统包 |
| `--gui` | 增加 ImGui 1.91.9b、ImPlot 0.16、图形构建和测试。默认检测 SDL2 手柄支持 |
| `--reports` | 用 curl 从 Release 取回报告和样本，校验 SHA-256 并核对六批原始参数与逐局指标 |

构建日志在仓库根目录的 `logs/restore-*/`。默认并行编译 4 个任务，内存较小时可用 `TB_COMPILE_JOBS=2 bash restore.sh`。已安装系统依赖的无窗口服务器只需要 `bash restore.sh`。进入 `TrayBot-C/` 后执行以下测试。

~~~bash
./build/traybot demo --headless --speed unlimited --controller classical --out run/first-v1
./build/traybot demo --headless --speed unlimited --controller mpc --terrain route --grade-deg 8 --out run/first-v2
./build/traybot replay --run run/first-v2 --verify --out run/first-check
~~~

同名目录有数据时请选用新的输出名。模拟器的 `metrics.json` 给出任务成败和指标，原生复验看 `replay.json`。图形版可以用 `./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8`。实际显卡、帧率与帧间隔在 `graphics.json`，实时率在 `metrics.json`。新的显卡与驱动要实测。键盘模式可用 `./build-ui/traybot drive --input keyboard`。

## 在新机器上复测 D250

[里程碑数据](D250-Milestone.md#复核数据)可直接复算。[试驾](Driving.md)用 `mpc22-448` 或 `sac-drive`。下面的自动道路试验保留原版基线。用 `--controller mpc21` 选择 V2.1，省略车型参数就是 D250，每轮 8 N·m。要重现第一轮底盘对照，加 `--wheel-nm 6`。要换回最早的 220 mm 轮径，用 `--hardware base`。

- [传感器修复后的复测](ReviewFixes.md)使用当前默认时钟。旧记录回放时自动选择原时序。手动复跑旧清单时加 `--legacy-sensors`。
- [V2.2 轮端与托盘联动复测](WheelAllocation.md#在另一台机器上复测)会先重建 D250 的 V2.1 对照，再运行原清单和两批随机工况。所需代码、种子和[对照结果](../reference/d250-wheel-study.json)均在仓库中，无需下载历史报告包。
- [三档扭矩试验](Torque.md#复验)给出了过槽示例和完整重跑命令。三档共 7,857 场，统计结果可以和 [d250-torque.json](../reference/d250-torque.json) 逐项比较。
- [托盘响应表](../reference/d250-servo.tsv)记录了 240 场试验的球距、姿态、跟踪误差和回放摘要。只看数据和图表，可以直接打开[试验说明](Torque.md)。
- `tools/reproduce.py` 和 `tools/v21.py` 自动选择原车。用 D250 重跑 V2.1 的 2,619 场历史清单前，先运行 `python3 tools/hardware_study.py --group original --hardware d250 --list` 核对车型、传感器时序和轮端限幅。正式复跑按[底盘对照](Chassis.md)把 `--list` 换成 `--out run/d250-recheck`，每次使用新目录。

## 批量复验

以下在 `TrayBot-C/` 执行，只用已编译的无窗口程序和 Python 标准库。参数从 `tools/roads.py` 生成，工况编号和原验收结果在 `reference/road-cases.tsv`。克隆后即可查找、单局复原或批量核对，无需下载报告。

~~~bash
python3 tools/reproduce.py list step-10-left-v3
python3 tools/reproduce.py run delivery/sharp/v2/step-10-left-v3 --out run/rim
python3 tools/reproduce.py verify delivery/routes/ --jobs 4 --out run/check-route
python3 tools/reproduce.py verify all --jobs 4 --out run/check-all
~~~

单局 `run` 保留 `trial/` 中的完整轨迹，示例是碰框失败，`pass=False` 且 `end=rim` 才与原结果相符。可用 `./build-ui/traybot replay --run run/rim/trial --speed 0.25` 查看。`verify` 对每一局重新积分，比较模型和回放文件的实际 SHA-256、物理步数、终止原因、判定、球距 RMS 和峰值。匹配失败时返回非零，在 `first_difference/` 保留首个差异和控制台日志。上层的 `error.txt` 记录工况与原因。相同轨迹下的原任务失败也计作复现一致。跨 CPU、编译器或浮点库时可能出现末位差异，不能把摘要不符自动算成复现成功。

| 冲击恢复批次 | 原控制对照批次 | 每批局数 |
|---|---|---:|
| `delivery` | `release` | 4,502 |
| `delivery-phase` | `phase` | 448 |
| `transfer-new` | `transfer-old` | 288 |

`verify` 默认在输出目录内创建临时轨迹，逐局回收，只保留 `matches.tsv` 及首个差异。建议在空间充足的 Linux 主机先用 `df -h /dev/shm` 查看共享内存。追加 `--ram` 可把临时写入移到共享内存。并发数越高，同时存在的轨迹越多。`tools/roads.py` 适合开发新工况或绘制全部时序曲线，它会保留每局原始数据。

## 验收报告与样本

D250 的[托盘与底盘权重](../reference/rl2-tray/README.md)随仓库提供。另需分发源码时，在 `TrayBot-C/` 执行 `bash tools/archive.sh ../TrayBot-source.zip`，输出路径须尚不存在。压缩包包含原生控制器依赖的 `rl/` 头文件、训练源码、模型、文档和校验表，不含 `run/`、构建缓存与外部依赖。

- 原始 Rev C、V1 平地版和 V2 平地版的源码分别在 `archive/rev-c`、`archive/v1-flat`、`archive/v2-flat` 标签下。可用 `git ls-tree -r --name-only archive/v1-flat` 查看，或在仓库根目录用 `git archive --format=zip --output=../TrayBot-V1-source.zip archive/v1-flat` 单独导出文件。
- Git 中的 `v2.0.0` 标记原验收快照。使用手柄运动档和右摇杆镜头控制时请构建主分支，见[窗口操作](Driving.md#窗口操作)。校验历史 `run/validated/recovery/frozen.sha256` 时使用该标签或原始源码包。日常在主分支用 `sha256sum -c reference/baseline.sha256` 核对机械基线。
- [原始 Release](https://github.com/chubbyk-uu/TrayBot/releases/tag/v2.0.0) 含源码 ZIP、证据 ZIP 与两包的 SHA-256。[本地校验清单](archive/TrayBot-V1-V2.sha256)已移入历史档案，内容与发布时一致。证据包独立解压后双击 `打开报告.html` 即可浏览 23 个报告页、球距查询、6 组交互曲线和 6 段视频。只看报告无需构建。
- 在 `TrayBot-C/` 运行 `python3 tools/restore_reports.py` 可单独取回报告。已有压缩包时用 `python3 tools/restore_reports.py --archive /path/to/TrayBot-V1-V2-Final-Evidence.zip`。工具按仓库清单校验，已有的相同文件跳过，发现冲突先退出。临时下载文件用完自动回收，建议预留 2 GiB。
- 证据包提供全部 10,476 局的试验计划、逐局指标及 44 局原生复验输入。只看网页或运行 `reproduce.py audit` 用不到 `replay.bin`。如果已经清掉这些回放文件，运行下面两条 `evidence.py` 命令前先用 `python3 tools/restore_reports.py` 补齐。其余逐帧数据可用上面的 `run` 命令按需复原。首次开发的调参中间目录和旧构建缓存已清理，[历次交接](archive/status/README.md)的历史命令保留当时路径。

~~~bash
python3 tools/reproduce.py audit
python3 tools/evidence.py --verify-samples run/check-samples
python3 tools/evidence.py --verify-drives run/check-driving
~~~

后两条会额外写出 44 局完整复验轨迹。只需比对结果时，前述 `verify` 模式节省磁盘。证据包中的六份 `plan.json` 记录验收当时的可执行文件路径。复原工具只检查参数，用本机 `build/traybot` 运行。

## 离线校核与分析

下列步骤使用 Python 3.12。若终端自动加载了 ROS 或其他 Python 工程，先在独立终端清除继承的 Python 模块路径。`requirements-analysis.txt` 固定了本次复测用的四个直接依赖。

~~~bash
sudo apt-get install python3-venv
unset PYTHONPATH
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements-analysis.txt
python3 -m pip check
python3 -m unittest -v test_design
python3 check_design.py --all --out run/precheck
python3 check_design.py --height-mm 780 --mode linear_density --out run/extra780
PYTHONPATH=tools python3 -m unittest discover -v -s tests -p '*.py'
~~~

## WSLg 的私有 Mesa

原生 Linux 使用系统驱动。WSL2 主机若需要复现本项目使用的 D3D12 补丁，可选用下面的配方。需要 Windows 显卡驱动、WSLg 和 Ubuntu 24.04 x86_64。已有 `~/opt/agv-mesa-25.2.8/install` 时先检查现有运行库，构建脚本拒绝覆盖已有目录。使用 `--root` 改路径后，把 `TRAYBOT_MESA_PREFIX` 指向新目录里的 `install`。

~~~bash
sudo apt-get install build-essential ninja-build pkg-config dpkg-dev patch curl python3 \
  libglvnd-dev zlib1g-dev libzstd-dev libexpat1-dev libdrm-dev libudev-dev \
  libelf-dev libunwind-dev libwayland-dev libx11-dev libxext-dev libx11-xcb-dev \
  libxxf86vm-dev libxrandr-dev x11proto-dev spirv-tools libxcb-glx0 libxcb-shm0 \
  libxcb-shape0 libxcb-dri2-0 libxcb-dri3-0 libxcb-randr0 libxcb-present0 \
  libxcb-sync1 libxcb-xfixes0 libxcb-render0 libxshmfence1
/usr/bin/python3 tools/wsl_mesa.py --jobs 6
./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8 --out run/gpu-test
~~~

脚本从 Launchpad 取回 Ubuntu 版本 `25.2.8-0ubuntu0.24.04.2` 和锁定的开发包，逐件校验后在临时目录打补丁、编译。安装在用户目录，保留运行库、日志与收据。默认驱动优先 NVIDIA，其他适配器可设置 `MESA_D3D12_DEFAULT_ADAPTER_NAME`。可用 `TRAYBOT_MESA=system` 显式选择系统 GL。进程拒绝常见软件渲染器。补丁与构建参数来源见[第三方说明](../tools/patches/README.md)。

## 实验记录与交接

每次批量试验保留配置、输入、逐场指标、回放摘要和关键失败片段。交接时在 [STATUS.md](../STATUS.md) 写明结论、车型与控制器、参数和种子、实际命令、指标与门槛、证据路径、失败或未测原因和下一条复现命令。历史结果保留当时的配置。

Git 中保留换机复现所需的源码、配置、依赖获取方法、参考清单和说明。保留 [V1/V2 校验清单](archive/TrayBot-V1-V2.sha256)，`tools/restore_reports.py` 用它核验证据包，`tools/archive.sh` 会将它收入源码包。保留不可替代的手柄实录。逐帧临时副本只有在确认可重建或能从已校验的归档恢复后才清理。

## 控制磁盘占用

D250 里程碑整理后，部分历史训练断点、回放池和遥测已打包。查旧路径先看[本地数据与解包方法](archive/LocalData.md)。

保留源码、`results/`、当前使用的构建及依赖和需要的实验。`run/` 是项目的实验输出区，清理前先辨别自己新做的实验和可重新下载的报告。`logs/` 是恢复日志。`.deps/` 中有原生运行库，移走后须重新构建。优先用 `du -h --max-depth=1 run | sort -h` 定位用量，再针对已归档的具体批次处理。不要把私有 Mesa 或其他共享工具链放进实验目录。

WSL 内部的 `df -h /` 与 Windows 宿主卷的剩余空间分别统计。动态 VHDX 可能需要另行压缩。先在 Windows PowerShell 用 `wsl.exe --help` 确认版本支持 `--compact`，用 `wsl.exe --list --verbose` 核对发行版名称。保存工作、退出该发行版里的会话后，才能在 Windows 侧运行 `wsl.exe --manage Ubuntu-24.04 --compact`。[微软 WSL 实现](https://github.com/microsoft/WSL/blob/99a666031543363a9147557cf961933567b3cf65/src/windows/service/exe/LxssUserSession.cpp#L1936-L1990)会在压缩前[终止目标发行版的运行实例](https://github.com/microsoft/WSL/blob/99a666031543363a9147557cf961933567b3cf65/src/windows/service/exe/LxssUserSession.cpp#L2632-L2641)。

开发机上的手柄原始记录、历史遥测和压缩包另有[恢复说明](archive/LocalData.md)。这些文件不随 Git 下载。
