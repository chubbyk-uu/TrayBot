# TrayBot TB–01 · Rev C

TrayBot 靠两个轮子保持平衡，用双轴托盘接住自由滚动的小球。控制器通过惯性传感器和编码器估计车身与托盘的姿态，再根据小球挡住了哪些光束估计球的位置。两组光幕各有 160 束光。仿真保留了传感器延迟，也保留了托盘转动对车身的反作用。

第一次运行请看[仓库首页](../README.md)。下面的命令都在 `TrayBot-C/` 中执行。每次试验都要用新的输出目录。

## V2.1 快速体验

先看一趟 8° 坡道演示。车会自动起步、过障、下坡并停车。按空格暂停，用 1～6 切换视角。

~~~bash
./build-ui/traybot demo --controller mpc21 --terrain route --grade-deg 8
~~~

想自己开，可以用手柄从场地中心出发，或用键盘从坡道起步。[驾驶场地图](docs/V21.md)里标出了 11 个起点，按键见[窗口操作](#窗口操作)。

~~~bash
./build-ui/traybot drive --controller mpc21 --terrain arena --input gamepad --drive-profile sport
./build-ui/traybot drive --controller mpc21 --terrain arena --spawn slope --input keyboard
~~~

没有窗口或手柄也能复测。下面的命令会重放同一组 90 秒驾驶指令，方便比较改动前后的球距和车速。

~~~bash
./build/traybot drive --controller mpc21 --drive-profile sport --headless --inputs reference/sport --duration-s 90 --out run/sport21
~~~

## 怎么选底盘和控制器

底盘和控制器可以分开选。当前默认底盘是 **D250**，默认控制器是 V1。要用 V2.1，请写上 `--controller mpc21`。

| 想跑的配置 | 参数 |
|---|---|
| D250，轮径 250 mm，离地 100 mm，每轮最大连续扭矩 8 N·m | 默认，或写 `--hardware d250` |
| D250，每轮上限改为 6 或 7 N·m | `--wheel-nm 6` 或 `--wheel-nm 7` |
| 原车，轮径 220 mm，离地 80 mm，每轮上限 4 N·m | `--hardware base` |
| V1 经典反馈、V2 预测控制、V2.1 带托盘惯性测量的预测控制 | `--controller classical`、`--controller mpc`、`--controller mpc21` |

D250 搭配 V2.1 使用新版光幕时钟，在原清单中通过 2,383 / 2,619 场（90.99%），其中常规组 567 场全过。[复测记录](docs/ReviewFixes.md)列出了与旧版的差异。[底盘对照](docs/Chassis.md)解释了为什么加大车轮，[扭矩试验](docs/Torque.md)记录了车身纠偏变快后托盘的反应。两轴云台的最大连续扭矩一直是各 4 N·m。

V2.1 会记录[左右轮离地的估计结果](docs/WheelContact.md)。根据离地判断调整力矩的试验在新路况上没有稳定收益，因此默认关闭。[冲击试验](docs/ImpactStudy.md)还记录了车身越过 35° 后的运动和两种轮端反馈的效果。

[逐项复查](docs/AuditFollowup.md)列出了回放、界面、手柄和各项控制试验的结果。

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

单条路线只展示一种情况。[V2.2 试验记录](docs/WheelAllocation.md)列出了 2,619 场原清单和 960 场新随机工况的结果，包括新增通过、退步和实测入段速度。[配对数据](reference/d250-wheel-study.json)随仓库提供。

## V1、V2 已发布结果

原发布数据使用 `--hardware base`。下文列出的本地文件需要[恢复证据包](docs/Restore.md#验收报告与样本)。Git 仓库本身已含六批路测的复原索引，无需下载视频就能用 `python3 tools/reproduce.py list` 查询，或按[批量复验](docs/Restore.md#批量复验)重跑指定工况。

打开本机验收网页（`run/validated/index.html`） · 按球距和速度选路况（`run/validated/center.html`） · 双版本实录（`run/terrain/delivery/media/TrayBot.mp4`） · 冲击恢复前后（`run/validated/recovery/report.html`） · 冲击对照视频（`run/validated/recovery/media/TrayBot.mp4`） · [验收摘要与各高度数据](docs/Validation.md) · GPU 实测（`run/validated/bench-recovery/report.md`）

V1、V2 已通过平地 M3 全释放验收，以及每版 567 局常规与交叉路测。建议先用 V2 在 1.2 m/s 下体验上下坡、起伏路、凸台、凹槽和凹坑。标称平地两版球距峰值均小于 9 mm。该速度下，两版各通过 16 条连续坡道颠簸路线。只算过障时段，V1 与 V2 球距 RMS 平均为 9.81、7.12 mm。

计入压力档，4,502 局正式路测、448 局位置对照和 288 局新条件复验共通过 4,336/5,238。恢复控制比原控制新增 152 局通过，仍有 902 局失败。3 m/s 左轮撞 10 mm 直角凸台会碰框，极陡坡道会触地。冲击时的轮载和球盘接触力超出原非冲击选型范围，实车需要另行核验。详见 冲击和凸台位置分析（`run/validated/contact-delivery/report.md`）。

要核对历史回放，先用下面的第一条命令从 [v2.0.0](https://github.com/chubbyk-uu/TrayBot/releases/tag/v2.0.0) 补齐报告和样本。后两条分别重放 36 场路测和 8 段驾驶实录，会写出完整轨迹。只想核对数字时，按[批量复验](docs/Restore.md#批量复验)操作更省空间。

要重新生成网页，在数据齐全时运行 `/usr/bin/python3 tools/overview.py`。只有生成网页才用到 Ubuntu 的 `python3-markdown-it`。

~~~bash
python3 tools/restore_reports.py
python3 tools/evidence.py --verify-samples run/my-replays
python3 tools/evidence.py --verify-drives run/my-drives
~~~

## 路面测试

现在对比算法用 [D250 同场测试集](docs/Course.md)。常规和挑战各 156 场，另有 40 场边界探索。四种方案的成绩已随仓库保存。下面第一条命令直接比较 V2.1 和一份残差 PPO 权重的历史成绩，第二条用 V2.1 重跑全部 352 场。

~~~bash
mkdir -p run
z=$(mktemp -d run/course-XXXXXXXX)
python3 tools/course_compare.py reference/course-v1/mpc21.tsv reference/course-v1/B-0250.tsv > "$z/paired.json"
python3 tools/course.py --controller mpc21 --jobs 12 --out "$z/mpc21" > "$z/mpc21.log" 2>&1
~~~

V1 用 `--controller classical`，V2 用 `--controller mpc`。两版默认使用 `--stabilization recovery`，先稳住车身和托盘，再纠正单轮冲击留下的航向偏差。复现第一轮抗冲击实验用 `--stabilization adaptive`，更早的基础控制用 `--stabilization standard`。`--target-mps` 设置目标车速，`--speed` 只设置运行倍率。每次运行生成独立记录，不能覆盖已有目录。

~~~bash
./build-ui/traybot demo --controller classical --terrain uphill --grade-deg 12 --camera 2
./build-ui/traybot demo --controller mpc --terrain downhill --grade-deg 12 --camera 2
./build-ui/traybot demo --controller mpc --terrain rough --relief-mm 10
./build-ui/traybot demo --controller mpc --terrain step --side left --relief-mm 10 --sharp --speed 0.25
./build-ui/traybot demo --controller classical --terrain groove --side left --relief-mm 10 --length-m 0.22 --target-mps 2.6 --camera 6
./build-ui/traybot demo --controller mpc --terrain pit --side left --relief-mm 40 --length-m 0.24 --target-mps 3 --camera 4 --speed 0.25
./build/traybot road --terrain pit --side right --relief-mm 20 --controller mpc
python3 tools/roads.py --suite smoke --out run/my-check
python3 tools/road_report.py run/my-check
~~~

查看本机 路测交互页（`run/terrain/delivery/index.html`）、逐组报告（`run/terrain/delivery/report.md`）、极限扫描（`run/terrain/delivery/limits.md`） 和 [路面与控制说明](docs/Roads.md)。交互页直接用浏览器打开，可按工况筛选、放大峰值、查找失败原因和复制命令。图表需 NumPy 和 Matplotlib。独立源码包不包含本机 `run/` 证据或编译缓存。

平地与高度扫描见 V1 量化报告（`run/validated/delivery-v1/report.md`） 和 V2 量化报告（`run/validated/delivery-v2/report.md`）。同一路线的完整仪表见 V1 实录（`run/terrain/delivery/media/v1-route.mp4`） 与 V2 实录（`run/terrain/delivery/media/v2-route.mp4`）。另有[机构运动示意](TrayBot-Axes.gif)和[开发记录](STATUS.md)。

## V2 预测控制

`--controller mpc` 启用 40 步线性 MPC，`--controller classical` 为 V1。V2 保留相同的原生依赖和 500 Hz 内环。原始设计链接描述的是首次开发计划，当前已按追加任务实现 Roadmap 第 2 节。模型、预算与仿真复现见 [MPC.md](docs/MPC.md)。

~~~bash
./build/traybot test --stage M3 --headless --controller mpc --maneuver straight
./build/traybot test --stage M3 --headless --controller mpc --maneuver turn
./build/traybot test --stage M3 --headless --controller mpc --maneuver brake
./build/traybot test --stage M3 --headless --controller mpc --maneuver slalom
./build-ui/traybot demo --controller mpc
bash tools/mpc-acceptance.sh run/my-mpc
~~~

批量验收默认用 D250 对比 V1 和 V2。要用原车对比 V1 和 V2.1，运行 `HARDWARE=base MPC=mpc21 bash tools/mpc-acceptance.sh run/my-base-mpc21`。回放自动读取原记录中的车型。

## 构建

Ubuntu 24.04 x86-64 或 WSL2，GCC 13，C++20，CMake 3.22+。安装已有的依赖可跳过。下载使用当前 shell 的 HTTPS 代理。归档来自官方发布或对应版本标签，解包前逐个检查 SHA-256，网址和完整摘要见 [tools/deps.sh](tools/deps.sh)。

~~~bash
sudo apt-get update
sudo apt-get install build-essential cmake ninja-build libeigen3-dev nlohmann-json3-dev libgtest-dev libssl-dev curl
bash tools/deps.sh
export MUJOCO_ROOT="$PWD/.deps/mujoco-4.2.0"
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DMUJOCO_ROOT="$MUJOCO_ROOT" -DTRAYBOT_GUI=OFF -DBUILD_TESTING=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/traybot --help
~~~

系统已有 4.2.0 原生 SDK 时，直接设置 MUJOCO_ROOT，重配目录。程序核对头文件、动态库和版本。仅测控制和原始 C++ 接口可用 `-DTRAYBOT_CORE_ONLY=ON`，无需 SDK、图形库或 Python。无窗口版本没有显示、手柄及 Python 依赖。Release 默认使用 `-O3 -DNDEBUG`，可查各构建目录的 compile_commands.json。

~~~bash
sudo apt-get install libglfw3-dev libgl1-mesa-dev libpng-dev libsdl2-dev fonts-noto-cjk fonts-lato ffmpeg
bash tools/deps.sh --gui
cmake -S . -B build-ui -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DMUJOCO_ROOT="$MUJOCO_ROOT" -DTRAYBOT_GUI=ON -DBUILD_TESTING=ON
cmake --build build-ui --parallel
ctest --test-dir build-ui --output-on-failure
./build-ui/traybot demo --height-mm 830 --speed 1 --screenshot --out run/demo830
./build-ui/traybot drive --input keyboard
./build-ui/traybot drive --input gamepad
./build-ui/traybot drive --controller mpc --input gamepad --drive-profile sport --duration-s 60
~~~

SDL2 仅用于手柄，缺失时可以用键盘，也可指定 `-DTRAYBOT_GAMEPAD=OFF`。窗口采用 GLFW、MuJoCo mjv 场景、OpenGL 3.3 实例化、Dear ImGui 1.91.9b 和 ImPlot 0.16。可用 `--renderer native` 复核 MuJoCo mjr 原生绘制，本机 WSL 上此路径低于 30 FPS。默认 GPU 视图识别并拒绝常见软件渲染器，实际驱动、管线、帧间隔和内存写入 graphics.json 与 display.csv。MuJoCo Studio 可独立打开生成的 model.xml 检查装配，它不会运行本项目控制器。

### WSL 图形和时钟

补丁与独立构建步骤见[WSLg 的私有 Mesa](docs/Restore.md#wslg-的私有-mesa)。本机 WSLg 桌面进程默认查找 `~/opt/agv-mesa-25.2.8/install`，仅在本进程使用配套的 Gallium、GBM、GLX、EGL 和 D3D12，校验映射的驱动库和已有构建收据。可用 `TRAYBOT_MESA_PREFIX` 指向相同结构的私有安装，或显式设置 `TRAYBOT_MESA=system`。未安装私有栈时使用系统 GL，须按实际显卡和驱动复测。默认优先 NVIDIA，可通过 `MESA_D3D12_DEFAULT_ADAPTER_NAME` 指定适配器。无全局预加载。仿真按整数微秒调度，显示节拍、看门狗和性能计时使用单调钟。测试时可给单个进程注入 CLOCK_REALTIME 后跳，方法见 STATUS。

在无其他计算负载时复测。下列回拨只作用于本进程。内存对照先保持驾驶窗口零输入 300 s，再原速只读回放同一轨迹 300 s，采集 RSS。若有可用的 `nvidia-smi`，同时记录整卡显存。完成后对比两轮的 `graphics.json`，分析运行记录的预计内存。使用带 NumPy 和 Matplotlib 的 Python 环境。

~~~bash
cmake --build build --target clock_step
LD_PRELOAD="$PWD/build/libclock_step.so" ./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8 --out run/my-clock
./build/traybot replay --run run/my-clock --verify
bash tools/display-test.sh run/my-display
~~~

两分钟连续驾驶（`run/validated/endurance/report.md`） · V2 实录（`run/validated/endurance/v2-drive.mp4`） · 运动时的内存对照（`run/validated/moving/memory/report.md`）

以下补测需要 X11 或 WSLg、`xdotool`、NumPy 与 Matplotlib。Ubuntu 可用 `sudo apt-get install xdotool` 补装按键工具。程序只给本次启动并核对过进程号的 TrayBot 窗口发按键。两版依次运行，每版 120 s，在平地完成前进、倒车、左右绕圈、连续转向和停车。测量期间请保持窗口可见，避免额外键盘输入。第二条命令原速回放刚录制的 V2 轨迹并比较内存，第三条用 FFmpeg 导出视频。

~~~bash
python3 tools/drive_endurance.py run/my-drive
bash tools/display-test.sh run/my-moving run/my-drive/v2 run/my-drive/v2-device.csv
bash tools/video.sh run/my-drive/v2 run/my-drive/v2-drive
~~~

坡道往返与坡中停车（`run/validated/round-trip/report.md`） · V2 连续颠簸去程与倒车（`run/validated/round-trip/v2-return.mp4`）

坡道驾驶补测使用相同的窗口环境。两版各在 8° 上坡与下坡途中停车再起步，然后倒车返回。另测 8° 上下坡叠加 10 mm 颠簸的连续往返，核对两次经过左右坑的实际轮迹。每次往返过程中都不复位。

~~~bash
python3 tools/drive_return.py run/my-round-trip
bash tools/video.sh run/my-round-trip/route/v2 run/my-round-trip/v2-return
~~~

### 窗口操作

| 输入 | 动作 |
|---|---|
| W / S，A / D，方向键 | 前进、后退、左转、右转。松开平滑减速。自动演示中驾驶会记接管失败，重新开始手动局 |
| Xbox 类手柄左摇杆 | 向上为正车速，向左为正偏航，轴死区 12%，余下线性映射至当前档位的指令上限。用小幅操作核对方向。断开或超过 250 ms 未收到指令则缓停，保留平衡 |
| 右摇杆 | 左右环绕，前后调整俯仰。中心死区 15%，推得越大转得越快，松开后保持相对车身的角度 |
| LT / RT | LT 拉远，RT 拉近。扳机前 5% 为死区，按压深度控制缩放速度 |
| R3 / Y | 按下右摇杆恢复默认跟随角度和距离。Y 按一次切换一个视角，六种视角循环 |
| 空格，句号，R，Esc | 暂停或继续，单个积分步，重置，退出。手动中断原局保留失败记录 |
| [ / ] | 高度减或加 50 mm，限于 630～1030，自动重建。命令行支持任意合法小数高度 |
| 1～6，鼠标拖动，滚轮 | 跟随、侧视、正视、俯视、机头特写、轮地特写，旋转，缩放 |
| H，B，X，Z | 隐藏盘面、光束、轴向、俯视小窗放大。小窗橙色为真值，蓝色为遮挡中点，青色为估计 |
| − / =，F1，F12 | 调速，键位与实际力矩余量，保存 PNG。回放可拖动进度条 |

按 F12 会把当前画面保存到本局目录。首次截图以仿真毫秒数命名，后续截图另加序号，暂停换视角时也能分别保存。手动截图失败时，终端显示文件名和原因，驾驶继续。用 `--screenshot` 或 `--frames` 批量导出时，写盘失败会返回非零退出码。

`drive` 的键盘和手柄都支持 `--drive-profile standard|sport`。默认 `standard` 档的指令上限为 ±1.2 m/s 和 ±0.6 rad/s。`sport` 档直行可请求 ±1.9 m/s，原地转向可请求 ±2.0 rad/s。行进中根据速度和加减速状态收小转向请求，匀速 1.9 m/s 时约为 ±1.0 rad/s。松杆后平滑减速，建议预留 4 秒观察停车。两档均使用原有连续力矩限制。参数见 `traybot.json` 的 `motion` 和 `sport_drive`，实际档位随配置写入记录。

在 `drive --input gamepad` 窗口中，驾驶和调镜头可以同时进行，暂停时也能调镜头。右摇杆、扳机和视角按键只作用于显示。引导见 F1，操作统计见 `graphics.json` 的 `gamepad_camera`。回放保留车辆运动和驾驶指令，镜头可以重新选择。

本机 WSL 使用相邻的 `gamepad` 项目时，可通过 `gamepad status` 确认 Xbox 已连接。若同时存在其他虚拟手柄，在启动命令前加 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e`，仅选用该项目的 Xbox 虚拟设备。

`--speed` 设置仿真时间倍率，接受 0.1、0.25、1、5、10、unlimited。快放尽力执行，不跳物理步。自由驾驶可用 `--duration-s` 指定时长，默认 600 s，长时间高频记录需留磁盘空间。驾驶窗口失焦会将键盘指令归零。

## 验收和复现

每次 `--out` 须用新目录，省略则自动生成。下列命令以默认 830 mm、fixed_mass、种子 0 为起点。可选 `--mode linear_density`，高度变更后重新计算质量、惯量、传感器及离散 LQR，`--reuse-k` 仅复用 830 mm 固定质量增益。测试退出码 0 为通过，1 为指标失败，2 为配置或运行错误。批测保留所有失败局。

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
./build-ui/traybot replay --run run/demo830 --speed 0.25
./build/traybot replay --run run/demo830 --verify
./build-ui/traybot replay --run run/demo830 --illustrate
bash tools/video.sh run/demo830 run/my-movie
~~~

- `test --stage M3` 依次跑 0.3 和 1.2 m/s，`--compare` 另加 level、feedforward、半步和共同窗口。压力轨迹单列。可分别传 `--drop 0.1`、`--edge-error 0.1`、`--jitter-ms 5`、`--latency-ms 10`。M4 的每局延迟由种子决定。
- 一次完整 V1 批测可用 `bash tools/acceptance.sh run/my-tests`。包括故意全丢帧的负对照、十组高度、原始与复用 K、半步和重新积分，约需 7 GiB。带窗口的性能基准另跑。每种模式先预热再测 5 局，目标为平均及最低滑动秒均 ≥30 FPS，本项目将实时倍率容差设为 ±1%。
- `tools/benchmarks.sh` 串行运行两版的平地和 8° 坡道颠簸。加入 `--impact` 后，还会运行 3 m/s 左轮过 40 mm 凹坑。测量实时性时避免同时跑其他满负荷批次。`tools/performance.py` 从原生结果生成分项耗时、最低滑动秒帧数、回放一致性和 MPC 状态表。路测批次、磁盘估算、压缩和中断续做见 [路测说明](docs/Roads.md)。
- M1 固定球和双轴，M2 固定底座，M3/M4 全释放。停止条件、评分窗口和装配定义见 [设计第 6、7 节](TrayBot-Design.md)。播放器只读记录，`--verify` 根据 manifest、inputs 和种子重新积分比较差异。同构建做逐帧复现，跨平台须结合指标容差。回放和 KINEMATICS 示意不能代替动力学验收。
- `telemetry.csv` 前半部包括区间结束真值和起始观测。t_us 对应测量、估计、请求，区间动作含限幅前后及执行器实发，end_us 是积分后的状态。ir.csv 保留每次扫描的采样与可用时刻、整帧丢失、两组遮挡位图和只供评估的真值。events.csv 的 budget_mask 各位从低到高表示车体倾角、角速度、角加速度、轮轴线加速度、球接触力、关节角、关节速度、关节加速度、球轴向偏距和云台轴心线加速度。
- 每局 manifest.json 保存参数、MJCF 摘要、初态、试验选项、增益、构建和库信息，metrics.json 保存判定、调度计数、误差与计时。inputs.csv 中动作号依次为输入、暂停、单步、调速、重置、退出、接管，从 0 开始。replay.bin 为本机双精度快照。输入日志、回放或模型被改动时复测会拒绝。

## 离线机械校核与绘图

离线校核默认 D250。复现原车机械基线需加 `--hardware base`。也可以按[换机说明](docs/Restore.md#离线校核与分析)使用 venv。本机 conda 环境为 traybot。初次创建使用以下命令，已有环境先激活。

~~~bash
conda create -y -n traybot --override-channels -c conda-forge python=3.12 pip
conda activate traybot
python3 -m pip install -r requirements-analysis.txt
mkdir -p run
g++ -std=c++20 -Wall -Wextra -Werror -pedantic reference/smoke.cpp -o run/interface-test
./run/interface-test
python3 -m unittest -v test_design
PYTHONPATH=tools python3 -m unittest discover -v -s tests -p '*.py'
python3 check_design.py --all --out run/preflight
python3 check_design.py --height-mm 780 --mode linear_density --out run/h780
python3 tools/curves.py run/demo830
~~~

省略 `--out` 时，离线校核在 `run/` 下新建目录。已有目录和 `results/` 受保护。C++ 测试直接读取十组基线和独立的 780 mm 参考值，不会读取 `run/h780`。对机械量和离散增益用绝对误差 1e−8 加相对误差 1e−6。手动复跑时请替换已存在的实验目录。

## V3 训练环境自检

只跑仿真、手柄驾驶或回放可以跳过这一节。训练工具复用上面的 `traybot` 环境。先按[构建说明](#构建)备好 C++ 工具链、Ninja、Eigen 和 MuJoCo 4.2.0。本机用 RTX 5080 和 Python 3.12，安装后环境增加约 5.6 GiB，安装时还要留出下载包的空间。

在 `TrayBot-C/` 下执行。括号里的设置只对这几条命令生效，避免终端里自动加载的 ROS 包干扰检查。

~~~bash
conda activate traybot
(
  set -e
  unset PYTHONPATH LD_LIBRARY_PATH
  export PYTHONNOUSERSITE=1
  python -m pip install --no-cache-dir --only-binary=:all: -r requirements-rl.txt
  python -m pip check
  python tools/check_rl.py
)
~~~

自检先用合成数据在 GPU 上做 5 次 Adam 更新，核对 TensorBoard 读回的损失。随后在 `run/` 下临时编译 C++ 扩展，用同一个 D250 模型跑两份独立的 16 秒转弯仿真。一份直接运行 V2.1，另一份每 5 ms 接收一组额外力矩，叠加到 V2.1 的请求上再经过公共限幅。

四路残差全为零时，两份仿真的力矩请求、限幅结果、实发力矩、位置和速度应逐步相同。1 ms 步长检查 16,000 步，0.5 ms 检查 32,000 步。再给四个通道各加一个不同的值，检查差异是否在第 5 ms 按左轮、右轮、俯仰、横滚的顺序出现。脚本退出时清理临时构建和测试数据。这个检查不训练驾驶策略，也不改变原生程序的控制器。

## V3 并行采样和残差 PPO

[训练吞吐量实测](docs/TrainingSpeed.md)记录了 MuJoCo 前向计算复用和 CUDA Graph 的对照。24 路并行时，100 Hz 和 200 Hz 的训练吞吐量分别提高到原来的 1.92 和 2.22 倍。报告附逐批数据、显卡占用和复测命令。

[V3-D 干预时机对照](docs/V3-D.md)冻结了原有权重。门控让 271 场的入段速度与 V2.1 完全相同，公开挑战组比 V2.1 多过 3 场。另抽的 120 场里各过 101 场，仍用 V2.1 驾驶。

[V3-C2 对照](docs/V3-C2.md)修正了训练奖励的时间单位，并让关闭的动作通道退出 PPO 更新。在 16 条标准混合路上，纯轮端策略在起步加速时就开始影响后续跟速。报告中有分段回放、对照数据和复测命令。

V3 尝试用一个小网络修正 V2.1 的四路力矩。第二轮消除了直行时的左右偏置，原先碰框的一条直角槽通过了。但换到 480 场新工况，V2.1 通过 299 场，首轮 PPO 通过 297 场，第二轮通过 295 场。16 条标准混合路三组全过，V2.1 的小球最靠近盘心。手柄、演示和原生验收继续用原来的控制器。

完成上面的环境自检后，按[首轮训练说明](docs/archive/v3/ResidualPPO.md#复测)构建可选的 `traybot_rl` 模块。[第二轮报告](docs/archive/v3/ResidualSymmetry.md)记录了落地前后的轨迹，[V3-C 小规模训练](docs/archive/v3/V3-C-results.md)比较了轮端、云台力矩和云台目标角。各轮都保留了代表权重，复测无需重新训练。

## V5 高层强化学习调节 MPC

[配对试验](docs/V5.md)在 96 个新开发工况上比较了常驻和冲击门控两种策略。1 ms 下六份 V5 与 V2.1 均通过 69 场，没有救回提前终止局。128 秒零指令时，常驻策略漂移 0.28～0.62 m，门控保持原位。[接口与选频](docs/V5-E0.md)记录了三路修正的实际作用。原有驾驶配置不变。

## V6 用强化学习替换 MPC 外环

[学习外环试验](docs/V6.md)保留 500 Hz 内环和 V2.1 恢复逻辑。50 Hz 整局探索组在 240 条新道路上通过常规 101/104、挑战 85/104、边界 20/32。与 V2.1 相比，挑战少过一场、边界多过一场，平均球距更大。128 秒驻车漂移 51.77 mm。实验使用原生离线评测与手柄记录回放，没有接入桌面试驾菜单。

## 无手柄时使用 ROS 2 键盘

先按上文编译桌面版。WSL 上另装 Jazzy 的 `teleop_twist_keyboard`、`rclcpp`、`geometry_msgs`、ament 和 Ninja。在项目目录分两个终端启动。第一个终端会编译独立桥并打开窗口，第二个终端保持焦点。

```bash
bash tools/ros2-drive.sh --controller mpc21 --stabilization recovery --terrain arena
# 第二个终端
bash tools/ros2-drive.sh keys
```

在第二个终端用 `i` 前进，`,` 倒车，`j / l` 左右转，`u / o` 边走边转，`k` 立即清零指令，Ctrl+C 关闭键盘节点。窗口内仍用空格暂停、R 重置、Esc 退出。终端不报告松键，单次点按最多保持 750 ms，连发后停键最多保持 250 ms。停车请按 `k`。暂停和重置后需要新指令。

桥只订阅 `/traybot/cmd_vel` 的 Twist，要求恰有一个发布者。使用相同 ROS_DOMAIN_ID，避免其他节点向该话题发指令。线速度 x 和角速度 z 按所选档位截幅，之后沿用原有指令处理。桥断开、命令过期或检测到发布者数量异常后输入回零。记录的 `inputs.csv` 是送入仿真的指令，回放不依赖 ROS。普通构建和原有手柄、WASD 用法不变。

## V4.1 手柄试驾

[双路线复测](docs/V41-Dual.md)包含两种模型的遥控、停车、光幕故障和道路结果。长期停车优先用 `dagger41-quiet`。PPO 驻车版三颗种子中有两颗的 128 秒净位移超过 50 mm。

`ppo41` 和 `ppo41-quiet` 加载联合训练种子 84100001 微调 16 批的 PPO 权重。`dagger41` 和 `dagger41-quiet` 加载该种子微调前的权重。两条路线的 `-quiet` 共用驻车降增益，运动指令和机械参数相同。用 ROS 2 键盘可运行 `bash tools/ros2-drive.sh --controller ppo41-quiet --terrain arena`。用手柄时运行

```bash
./build-ui/traybot drive --controller ppo41-quiet --terrain arena --input gamepad
```


停车后观察盘面，建议先用 `dagger41-quiet`。它与 `dagger41` 使用同一份权重，在车和球都接近静止时逐渐减小球位和球速反馈。重放飞智手柄实录，停车横滚角 RMS 从 0.314° 降至 0.046°。参见[实录对比和剩余问题](docs/V41-Idle.md)。

```bash
./build-ui/traybot drive --controller dagger41-quiet --hardware d250 --terrain arena --input gamepad
```

若 WSL 同时有空闲 Xbox 和在线飞智设备，先用 `gamepad status` 核对连接。可在上面命令前加 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x37d7/0x2502`，选择本项目实测的飞智虚拟设备。

保留 `dagger41` 供对照，使用联合训练的第一颗种子 84100001，保持原生 200 Hz 四路力矩控制。用之前的 60 秒手柄实录复测，球距 RMS 为 2.54 mm，峰值 9.77 mm。新驾驶指令两档各 24 局均跑满，运动档只有 4 局满足全部指标，主要差距在跟速。见[三份模型和独立复核](docs/V41.md)。命令在 TrayBot-C 下执行，WSL 桥接使用 `gamepad start` 和 `gamepad status`。

```bash
./build-ui/traybot drive --controller dagger41 --hardware d250 --terrain arena --input gamepad
```

窗口会显示 V4.1 / DAgger。沿用下方的手柄键位。要比较运动档，在命令末尾加 `--drive-profile sport`。旧版 `dagger` 保持原样。

## V4 手柄试驾

在 TrayBot-C 目录下运行。WSL 使用本机 Xbox 桥接时先执行 `gamepad start`，用 `gamepad status` 确认连接。

```bash
./build-ui/traybot drive --controller dagger --hardware d250 --terrain arena --input gamepad
```

窗口显示 V4 / DAgger。左摇杆驾驶，右摇杆转动镜头，LT / RT 调距离，LB / RB 换起点，A 或键盘 R 重开，Esc 退出。未指定时长的试驾碰框后保留最后一帧，按 A 或 R 再来一局。[手柄同场复测](docs/ManualSuite.md)定位了首次试驾的大幅摇摆。恢复训练时的球状态估计后，原实录球距峰值从 190.27 mm 降到 12.86 mm。运动档仍可能碰框，日常体验建议选 `mpc21`。

驾驶用 [E6 冻结学生](reference/rl-e25g/bounded-1249002.npz)，程序校验模型摘要。原始摇杆指令保存在 inputs.csv。100 Hz 指令整形沿用当前档位的加速度和加加速度约束，使手动指令接近训练轨迹。学生按 200 Hz 直接请求四路力矩，经公共执行器限幅。没有 MPC 或 LQR 接管，运动档不保证平稳。该入口只供 D250 手动试驾，不影响原有评测。

## V4 端到端控制实验

[E6 六方同场对照](docs/V4-E6.md)已完成。公开挑战组 DAgger 过 138/156，PPO 过 134/156。另取新工况后，挑战组分别过 90/104、89/104。[零指令站立复测](docs/V4-E6.md#零指令站立为什么还会前移)显示，两者在 128 秒内分别前移 0.295、0.351 m，漂移持续到最后一个周期。[分层明细](reference/rl-e6/Tables.md)可用 Python 标准库复核。

[E4-B 端到端 PPO](docs/V4-E4B.md)从同一学生出发，弱、中两种锚定各训练 8,000 局。中锚定在 1 ms 和 0.5 ms 下分别通过 43/48、44/48，平均速度误差略有下降，球距没有稳定改善。保留[第 400 次 PPO 模型](reference/rl-e4b/medium/ppo-0400.npz)作为独立的强化学习对照。

**[第三轮纠错后冻结的 V4-DAgger](docs/archive/v4/V4-E25G.md)** 以 200 Hz 独立控制车轮和托盘。D250 仿真在 1 ms 和 0.5 ms 步长下均过 44/48，另外 96 场均过 91 场。[E3](docs/archive/v4/V4-E3.md)检查了探索噪声和价值预测。[E4](docs/archive/v4/V4-E4.md)对照两种 PPO 微调方式，带约束的策略守住通过数，球距没有稳定改善。现保留冻结学生，默认驾驶配置未变。归档权重和复测方法见 [E4 复测](docs/archive/v4/V4-E4.md#复测)。

[E2 纯行为克隆](docs/archive/v4/V4-E2.md)的 200 Hz 学生在 48 场开发工况中通过 43 场，V2.1 通过 45 场。学生能独立起停、转弯和过障，但单轮过槽后可能持续跑偏，换训练种子也会明显影响成绩。[删减力矩历史](docs/archive/v4/V4-E21.md)后更容易碰框，[增加航向记忆](docs/archive/v4/V4-E22.md)也没解决过槽跑偏。

[E0](docs/archive/v4/V4-E0.md)对照四档力矩保持，[E1](docs/archive/v4/V4-E1.md)验证独立推理和 GPU 更新成本。[E2.5 接管实验](docs/archive/v4/V4-E25.md)显示，过槽后教师能阻止车继续跑偏，但交接太晚时，车仍会越界。[第一轮 DAgger](docs/archive/v4/V4-E25C.md) 让三颗种子的最低通过数从 32/48 提高到 40/48（末段降权），但停车后球和托盘抖动加重。[分通道接管实验](docs/archive/v4/V4-E25D.md)把左右慢摆和托盘点头分开测了。过槽后只接管双轮差动，降权组最大横移的均值从 0.89 m 降到 0.22 m。接管只用于诊断，默认控制器不变。

[第二轮 DAgger](docs/archive/v4/V4-E25E.md) 加入航向记忆后，三颗种子在两档积分步长下的 288 次开发路测全部完赛，各通过 121/144。单轮过槽横移减半，停车时却出现约 100 Hz 的力矩振荡，继续保留为实验模型。

[抗振对照](docs/archive/v4/V4-E25F.md)只在训练时给六帧历史力矩加噪声。F1 在仿真中把停车末秒球距 RMS 从 9.98 降到 1.32 mm，1 ms 和 0.5 ms 步长的开发路测分别通过 123/144、124/144。入障后一秒球距略有增加，仍需改善跟速。推理时没有加噪声，默认控制器不变。

## 原始设计资料

| 阅读顺序 | 需要知道的内容 |
|---|---|
| 1 · [PROMPT.md](PROMPT.md) | 本地 Codex 执行任务，含优先级和验收要求 |
| 2 · [TrayBot-Design.md](TrayBot-Design.md) | 机械装配、动力学、红外光幕、控制律、M0～M5 验收 |
| 3 · [Runtime.md](Runtime.md) | 构建、线程、时序、接口、性能测量和命令行 |
| 4 · [Roadmap.md](Roadmap.md) | V1 接口、V2 线性 MPC 与 V3 残差 PPO 实验设计。端到端进展见 [V4 方案](docs/V4-Plan.md) |
| [reference/control.hpp](reference/control.hpp) · [reference/smoke.cpp](reference/smoke.cpp) | 可独立编译的 C++20 接口样例和测试，不含控制律 |
| [traybot.json](traybot.json) · [boxes_mm.json](boxes_mm.json) · [hardware.json](hardware.json) | 参数源与车型配置，机械图纸和配置保留 TB01-B 版本号 |
| [layout.png](layout.png) · [gimbal.png](gimbal.png) · [TrayBot-Axes.gif](TrayBot-Axes.gif) | 总图、云台图与非比例运动示意，另附 SVG |
| [geometry.py](geometry.py) · [check_design.py](check_design.py) · [test_design.py](test_design.py) | 离线校核和 8 项回归测试 |
| [results/summary.csv](results/summary.csv) · [results/detail.json](results/detail.json) | 十组基线、惯量、K、构件位置和预算。逐对间隙与测试记录也在 results 下 |


[V6.1 复测](docs/V61.md)给每个模型训练了 7,200 局。50 Hz 在新挑战组与 V2.1 同过 92/104，平均球距 RMS 为 6.67 和 4.53 mm。驻车漂移改善，但连续驾驶仍会出界。复核冻结结果可在原生训练模块构建后运行 `PYTHONPATH=build-rl:rl:tools python rl/v61_verify.py`。

[V7 从零训练与验收](docs/V7-7.md)使用 50 Hz 策略和 500 Hz 单电机伺服。三份策略各过 M4 的 200 场，但 M3 的 3 m/s 转弯全部跟速失分。独立挑战组通过 61～67/104，V2.1 通过 87/104。在训练环境运行 `PYTHONPATH=build-rl:rl:tools python rl/v7_verify.py` 可核对归档，无需重跑留出。

[V7.5.3](docs/archive/v75/V753.md)在 [V7.5.2 的 EMA 权重](reference/rl-v752/stage2/)上离线校准驻车状态对应的一列权重，保留原网络和两份成绩。标定版通过双步长平地验收，冷启动时仍短暂后退约 13 mm。运动档 0/4，飞智实录在驾驶场碰框。复测见[标定与验收命令](docs/archive/v75/V753.md#复测命令)。

[V7.5 道路对照与复测](docs/V75-Summary.md)保留了每轮的通过和失分记录。最终候选 F 融合了两份冻结策略，开发道路两档均过 32/48，另抽 96 场分别过 64、63 场。运动档仍为 0/4，驾驶场实录回放仍会碰框。
