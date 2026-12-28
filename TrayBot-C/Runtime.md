# V1 原生仿真与控制工程

这里记录 V1 的运行设计和后续扩展。原车的物理参数、符号和验收阈值见 [TrayBot-Design.md](TrayBot-Design.md)。首次编译和日常使用请看[工程手册](README.md)。

当前默认底盘是 D250。程序先读 `traybot.json` 和 `boxes_mm.json`，再按 [hardware.json](hardware.json) 应用车型参数。D250 的左右轮各限 8 N·m，俯仰和横滚各限 4 N·m。用 `--hardware base` 可按原车参数运行。回放直接读取该场试验保存的配置。

## 1　最小可运行工程

先让无窗口版本完成 M0、M1。桌面版复用同一物理与控制实现。优先采用 WSL2 Ubuntu 24.04 的 Linux 文件系统，建议 GCC 13、CMake、Ninja。无窗口程序须能脱离 Python、训练框架、ROS 2 和窗口系统运行。Python 用于训练、离线校核、实验编排和分析。[ROS 2 键盘](docs/Driving.md#无手柄时使用-ros-2-键盘)通过独立桥接入。

| 建议目标 | 职责 | 依赖边界 |
|---|---|---|
| tb_core | 数据类型、观测估计、轨迹、控制器、限幅、时钟 | C++20 和 Eigen 定长矩阵。公开头文件不含 MuJoCo、UI 或 Python |
| tb_sim | JSON 配置、MJCF 生成、MuJoCo 步进、传感器和执行器 | MuJoCo 4.2.0 原生 SDK、nlohmann/json、tb_core |
| tb_eval | 工况、失败判定、真值评分、统计与轨迹 | 单向读取仿真记录，禁止将真值传回控制器 |
| traybot | 命令行、运行管理、异步记录 | 结构化数据独立写盘，诊断日志可用 spdlog 异步模式 |
| tb_ui | 视图、调参、键盘与手柄输入 | 可选编译，GLFW、mjv/mjr、Dear ImGui、ImPlot。SDL2 只负责手柄 |
| tests | 数值对照、时序与闭环测试 | GoogleTest 和 CTest，纯控制测试可脱离 SDK 构建 |

**依赖管理**　使用 [官方发布包](https://github.com/google-deepmind/mujoco/releases/tag/4.2.0) 的 Linux x86_64 头文件和共享库，或同标签源码构建。提供 MUJOCO_ROOT 路径覆盖和清晰的查找失败信息。先查已有 SDK，再下载所需依赖。记录来源、版本、校验值和编译选项。优先使用导出的 CMake 目标，缺失时显式查找头文件和库，用可移植的 RPATH 处理运行时依赖。不得混入别的 SDK 或依赖激活 Python 环境。启动时验证 mjVERSION_HEADER 与 mj_version() 一致，打印 mj_versionString() 并检查目标版本。实际 API 以锁定版头文件为准。

下面给出目标命令。以项目根目录为工作目录，MUJOCO_ROOT 指向本机解压后的 SDK 根目录。V1 无窗口构建应跳过所有 UI 依赖查找，并能在没有 DISPLAY、Wayland、显卡与 Python 的环境跑物理测试。

~~~bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DMUJOCO_ROOT="$MUJOCO_ROOT" -DTRAYBOT_GUI=OFF -DBUILD_TESTING=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/traybot check --height-mm 780 --mode linear_density
./build/traybot test --stage M1 --headless --height-mm 830
./build/traybot test --stage M3 --headless --controller classical --tray-mode closed_loop --seed 0
./build/traybot test --stage M4 --headless --seed-range 0:19
./build/traybot sweep --headless --all-heights --both-modes
./build/traybot bench --headless --speed unlimited
~~~

~~~bash
cmake -S . -B build-ui -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DMUJOCO_ROOT="$MUJOCO_ROOT" -DTRAYBOT_GUI=ON
cmake --build build-ui --parallel
./build-ui/traybot demo --height-mm 830 --speed 1 --out run/demo830
./build-ui/traybot drive --input keyboard
./build-ui/traybot drive --input gamepad
./build-ui/traybot drive --input gamepad --controller mpc --drive-profile sport --duration-s 90
./build-ui/traybot replay --run run/demo830 --speed 0.25
~~~

单次运行默认写入独立目录。命令行优先于 JSON，拒绝非法值，支持 --help。缺少图形支持时提示如何使用无窗口测试。测试进程区分通过、指标失败和配置错误，失败返回非零，批测不中断其余工况。上述命令不应假定已安装训练工具。

### D250 手动驾驶

省略 `--controller` 时使用 V1。当前两款[驾驶场对照](docs/D250-Milestone.md)均可通过 `drive` 运行，记录和回放沿用各自的配置。

- `mpc22-448` 与 `mpc22-fast` 共用 V2.2 世界系横滚控制。双轴关节目标 ±25°，实际机械限位 ±30°。[两档差别](docs/V22-Fast.md)涉及起停整形和角度预警时的求解条件。
- `sac-drive` 从[归档](reference/rl2-tray/README.md)加载底盘和托盘权重。底盘策略先给出轮速增量，托盘策略在同一拍读取增量和已经到达的观测。策略 50 Hz、伺服 500 Hz、公共执行器 1 kHz。学习策略保留独立的世界系目标范围。

### V2.1 扩展

`--controller mpc21` 启用托盘 IMU 辅助的光幕估计与新版预测、恢复控制。V1 和 V2 的选择及评分方式不变。`drive --terrain arena` 在 60 m 方形场地自由驾驶。`--spawn` 选择平坦的初始位置，切换车道通过结束当前局并重建模型完成。地图与接触真值只用于仿真、显示和评估。

`--control-study` 可在 V2.1 的 test、road 或 drive 中单独试验偏航模型、转向、冲击恢复、姿态估计和饱和梯度。选项与复测数据见[审核复查](docs/AuditFollowup.md)。默认关闭，不能与其他控制模型试验叠加。

V2.1 的 Sport 档可显式加 `--impact-guard` 开启冲击后降速保护，默认关闭。原有失测、托盘越界及偏航保护保留。

`road` 和 `drive` 可加 `--gimbal-tau-ms MS` 比较两轴电机的转矩响应。默认 0。正值按电机周期离散一阶环节，输入为公共限幅后的力矩，按当拍转速重新限幅后施加，轮端不变。遥测中 `req`、`lim`、`tau` 依次为请求、滤波前限幅值和实际转矩。饱和率按请求与限幅值计算，避免将跟踪滞后误判成饱和。参数随配置记录供回放重积分。

`drive --headless --inputs DIR --duration-s S` 按仿真时刻重新施加 `DIR/inputs.csv` 中的运动指令，适用于跨控制器比较。输入为映射后的 SI 值，只接收动作 0，时刻必须非递减、对齐物理步长且小于持续时长。无新命令时保持，停车要显式回零。重现同一次实时调度和超时决策用 `replay --run DIR --verify`。详见 [V2.1](docs/V21.md)。

## 2　从配置到物理模型

车型、高度或立柱质量模式改变后，按新配置重建模型，重算惯量、传感器位置和控制增益。内部使用 SI 单位，角度用弧度。

1. 统一解析 traybot.json 和 boxes_mm.json。毫米、角度、转速在边界转为 SI。加载时校验输入、单位、尺寸、转动惯量正定性和采样周期整除关系。禁止在各模块散布默认尺寸。保存解析后的配置、实际 MJCF 和文件摘要。
2. 在 C++ 初始化阶段复现 geometry.py 的坐标链、组合质心和平行轴定理。对照 results/detail.json 的十组基线和独立 780 mm 数据。建议比较质量、长度、惯量时分别以 kg、m、kg·m² 为单位，先用绝对误差 1e-8 加相对误差 1e-6，旋转惯量先换到相同坐标系。可先用离线生成的黄金数据做单元测试，交付的可执行程序不从结果表查高度。
3. 由配置构造平面 D、A、B。按 2 ms 零阶保持离散化，用增广矩阵指数得到 Ad、Bd。Eigen 固定维数求解离散 Riccati 方程。可从 P=Q 迭代，检查相对残差、迭代上限与闭环谱半径，失败明确退出。用 SciPy 的 K 作独立对照。此处总轮矩增益仅为起点，MJCF 上的修订值另存，保留原值和原因。对照复用默认 K 时明确标记。
4. 在重建时清理旧模型的索引、环形缓冲、传感队列、估计状态和参考积分。重新绑定四个电机、两个 IMU、关节与接触体。模型卸载需等读者释放旧快照。对 M1、M2 建独立夹具模型，M3 自动检查没有锁定关节、辅助支撑、隐藏弹簧或外加扶正力。
5. 编译 MJCF 后按名称获取关节、执行器与传感器索引，核验 joint axis、qpos 地址、dof 地址、gear、armature、限位、摩擦和碰撞开关。完整模型 nq=18、nv=16、nu=4。用 mj_forward 初始化并做最小脉冲、斜面和无穿透测试。自由体四元数归一化。每个试验从完整 reset 开始。

## 3　三条执行路径

| 路径 | 所有权与允许操作 | 慢时如何处理 |
|---|---|---|
| 物理与控制线程 | 独占在线 mjData，固定顺序执行采样、估计、控制、执行和 mj_step。无窗口时可直接用主线程 | 不跳物理步。禁用热路径动态分配、同步写盘和等待 UI |
| 窗口主线程 | 持有 OpenGL 上下文，接收只读快照并发布带时间的驾驶指令 | 来不及绘制就丢旧画面，不改变物理与控制周期 |
| 记录线程 | 消费预分配的有界队列，批量写轨迹、事件、性能统计及诊断日志 | 记录溢出计数。验收记录缺失则该次结果无效，增加容量后重跑 |

快照使用有所有权交接的 SPSC 队列或三缓冲，禁止渲染端直接访问在线 mjData。必要时基于只读模型和渲染专用 mjData 恢复同一时刻的状态并更新派生量，禁止在渲染侧触发控制回调。暂停、单步、重置和高度切换通过指令队列在物理步边界生效。任一端不得重用仍在读取的缓冲区。

## 4　时间与因果顺序

用 int64 微秒或等价整数仿真刻度计算到期事件，所有频率从配置派生。控制周期不随墙钟或渲染帧率改变。实时节拍、性能计时和看门狗使用单调时钟。区间采用左闭右开，t=0 触发首轮。默认和半步长下的 1 s 计数如下。

| 事件 | 周期 | 1 ms 步长 | 0.5 ms 步长 |
|---|---:|---:|---:|
| 物理积分 | 1 或 0.5 ms | 1000 | 2000 |
| 执行器限幅与下发 | 1 ms | 1000 | 1000 |
| IMU、编码器、平衡与云台内环 | 2 ms | 500 | 500 |
| 红外采样 | 5 ms | 200 | 200 |
| 速度、偏航、稳球外环 | 10 ms | 100 | 100 |

- 每步 t 先获取状态一致的传感量。明确 mj_step 返回后哪些派生量还属于上一拍。必要时在当前状态与上拍保持力矩下执行 mj_forward 刷新，再采样。记录额外开销，不用尚未求出的本拍力矩生成测量。
- 对到期传感器采样入队，交付 available_us ≤ t 的样本。红外首帧 t=0 采样、t=5 ms 才可见，t=10 ms 可用 t=5 ms 的第二帧。重复消费、乱序和无效帧分别计数。采样数与到达数分开统计。
- 估计器先融合新数据再给控制器当前预测。到期外环先更新参考，内环用最新参考求四路请求。执行器每 1 ms 独立施加转速及连续转矩限制，未到期保持前值。每物理步只推进一次 mj_step。
- 记录 t 的观测和请求、区间 [t,t+dt) 的实际动作、t+dt 的状态及对应接触事件。严格分开估计与真值时间戳。0.5 ms 对照用同一初值、参考、种子、离散控制周期与传感延迟，只有物理步长改变。
- 实时、0.1×、0.25×、5×、10× 与 unlimited 仅改变墙钟节拍。快放尽力而为。单步推进一个物理步。回放按记录时间显示，可在低帧率机器上慢放，不能把回放计为实测。

## 5　控制与传感器边界

按[设计第 5 节](TrayBot-Design.md)从几何遮挡生成光幕信号，区分采样和可用时刻。禁止用加噪球心真值代替光幕。

参考 [control.hpp](reference/control.hpp) 的类型与 [smoke.cpp](reference/smoke.cpp) 的测试。接口可按工程需要扩充，保持有版本号的观测字段表和以下边界。

| 数据 | 来源及内容 | 接收方 |
|---|---|---|
| Sensors / LightCurtain | 双 IMU 比力与角速度、轮与云台编码器、两组 160 位遮挡数组、采样及可用时刻 | 估计器 |
| Observation | 最新可用测量、估计姿态和速度、球位置和速度、有效性与年龄、参考、上次实发力矩 | Controller |
| MotionCommand | 目标前进速度 m/s、偏航角速度 rad/s，统一限速和限加加速度 | 轨迹整形与控制 |
| MotorCommand | 左轮、右轮、Pitch、Roll，顺序固定，关节输出端 N·m | 公共执行器模型 |
| TruthFrame | 位姿、实际球状态、接触、轮滑、能量与失败事件 | 评分、记录和显示，绝不回送控制 |

**估计与执行**　车身融合两轮与 IMU，托盘姿态用车身与关节正解并与盘上 IMU 核对。球滤波器用盘面局部 [x,y,vx,vy]，起步用匀速预测加过程噪声，测量为有效的遮挡中点。理想量化方差可由束间距平方除以 12 起步，再据残差调整。保持按样本时刻更新的滤波状态，另取副本预测到当前控制时刻。对迟到帧回溯重放或明确丢弃并计数，严禁对同一帧重复更新。未初始化、仅单轴有效或连续失帧时按设计第 5 节降级。相同观测历史与控制器初态下改变隐藏真值，输出必须一致。

**三种托盘策略**　--tray-mode level 令世界盘面水平，feedforward 只跟踪惯性加速度所需法向，closed_loop 叠加红外球位与速度反馈。三组共用姿态变换、关节 PD、重力补偿和执行器。同步报告因安全限速引起的任务跟踪误差。四路电机均使用本车型的连续转矩包络，禁用短时峰值。记下请求值、限幅值和物理引擎实际施加的关节力矩。

## 6　窗口、可复现性与性能

- 主视图提供跟随、正侧俯视与云台特写，切换隐藏托盘、光幕和坐标轴。俯视小窗叠加球轨迹、测量、估计及目标，真值单独标色。曲线显示车身俯仰、托盘绝对姿态与关节角、车速与转向、四路力矩余量、传感年龄、仿真倍率和 FPS。
- 自动驾驶、键盘和手柄均走同一运动指令接口。给出键位、摇杆死区、方向校准和失联缓停。失联时保持平衡内环。禁止用手柄直接修改位姿。无手柄可用脚本验证输入映射，实体测试标未测。
- 手动驾驶默认使用 `standard` 档。只有 `drive` 接受 `--drive-profile sport`。启用时从 `traybot.json` 的 `sport_drive` 读取指令上限，按装配惯量计算加速度余量，并在行驶中限制横向加速度请求。两档共用电机连续力矩限制，回放从记录的配置恢复档位。
- 窗口线程将左摇杆映射为驾驶请求，右摇杆、扳机、R3 和 Y 仅调整视角。镜头按单调时钟平滑，单次更新最多计入 50 ms。暂停和仿真变速不改变镜头操作速度。相机操作统计见 `graphics.json` 的 `gamepad_camera`，物理回放可以自由选取镜头。
- 每次输出 manifest.json、model.xml、metrics.json、telemetry.csv、events.csv 和带时间戳的回放。保存版本、编译选项、完整配置、种子、初值、扰动序列和用户输入。自动工况同构建复跑比较首次差异，跨平台按数值容差评估。回放轨迹和重新积分复测分别标识。
- Release 模式下以相同 16 s 自动工况先预热，再重复至少 5 次。比较无窗口不限速、无窗口加记录、窗口实时三种模式。按实际调用计时，报告感知、估计、控制、物理、整步 P50/P95/P99 与最大耗时，以及 steps/s、实时倍率 RTF、CPU 占用、FPS、日志丢失数。RTF=实际推进仿真秒数/墙钟秒数，区分休眠和计算，提前失败单列。测量前不承诺特定硬件性能。
- 对比同种子 GUI 与 headless 的自动模式、默认与 0.5 ms 复测。输出球 RMS 与峰值差、速度误差差、峰值转矩差和成功判定是否翻转。判定翻转要定位接触、时延和积分敏感性。

## 7　交付前自检

用干净构建目录复跑 README 中的命令。检查无窗口程序不会启动 Python 子进程、链接 Python 运行库或初始化窗口。对持续运行做分配检查，对并发快照做线程安全测试。先交出默认高度 M1 证据，再完成 M2～M5、批量实验和控制器接口测试。最后在 STATUS.md 列出每个阶段的实际命令、结果目录、失败与未测项。
