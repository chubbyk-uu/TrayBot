# TrayBot V1 开发与验收记录

工程根目录为 TrayBot-C。2026-12-19 首次实施，Ubuntu 24.04 WSL2，GCC 13.3，CMake 3.28，Ninja，24 个逻辑核。原始解压目录无 Git 元数据。保留 results/，原始文件摘要见 run/setup/baseline.sha256。

## 环境与预检

已阅读项目约定、PROMPT、设计与运行规格，开始环境搭建。下一条复现命令为 README 中的 C++20 接口自测。尚无整车实测结果。

预检通过。官方 4.2.0 Linux x86_64 发布包在 .deps/mujoco-4.2.0，来源与摘要见 run/setup/mujoco-release.json，校验通过。执行 `conda create -y -n traybot --override-channels -c conda-forge python=3.12 pip` 后使用该环境 `python -m pip install -r requirements-check.txt numpy==2.3.5 scipy==1.17.0 matplotlib clang-format`。版本见 run/setup/requirements.txt。

- `g++ -std=c++20 -Wall -Wextra -Werror -pedantic reference/smoke.cpp -o run/interface-test && run/interface-test` 通过，run/setup/smoke.log，仅验证接口。
- `python -m unittest -v test_design` 6/6，run/setup/unittest.log。
- `python check_design.py --all --out run/preflight` 十组 detail.json 对原始基线逐字段通过（绝对 1e-8、相对 1e-6）。
- `python check_design.py --height-mm 780 --mode linear_density --out run/h780` 通过，轴高 690 mm，立柱 280 mm，总质量 14.667 kg。下一步构建 M0 原生程序。

## M0 装配与物理检查

首次 Release 构建命令 `cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ROOT="$PWD/.deps/mujoco-4.2.0" -DTRAYBOT_GUI=OFF -DBUILD_TESTING=ON`，`cmake --build build --parallel && ctest --test-dir build --output-on-failure`，5/5 通过。含纯控制、接口、各夹具加载、十组及 780 mm 离线对照与原生物理测试。

默认 830 mm，fixed_mass，无扰动。run/setup/m0.json 与 verify.xml 记录第一版物理检查。全释放 nq/nv/nu 为 18/16/4，总重 15 kg，重心高 357.741 mm，O 高 740 mm。25 组姿态、238 对连续角域间隙下界 4.279803 mm ≥3 mm；静止各轮法向力 73.575 N，4 路脉冲方向通过；5° 下坡 0.610620 m/s²（理论 0.610713，允许相差 10%），末滑移 0.0000373 m/s。WSLg 上 Studio 的 OpenGL 后端先后出现 Wayland 限制与 GLXBadFBConfig，改用软件 Vulkan。首个视图隐藏托盘，已将盘面与边框调整到默认可见的显示组 2。下一步默认 H 锁盘固球，四组释放 10 s。

## M1 默认高度双轮站立通过

原始平面 K 不变。首次 `./build/stand run/stand-01` 四组均站立 10 s，但 ±5° 在 2 ms 时估计为 ±8.365°，每轮请求 4.979 N·m，实发限至 4。首拍加计近零，接触建立时垂直比力达 12.27 m/s²。修订前使用固定 g 做首拍归一化，修订后跳过尚未建立比力的区间，按测得的竖直比力归一化。未注入初始角或外力。`./build/stand run/stand-02` 峰值 2.831 N·m。诊断数据保存在 run/stand-01、run/stand-02。

正式复现 `./build/traybot test --stage M1 --headless --height-mm 830 --out run/M1-first`，`python tools/curves.py run/M1-first`。锁盘、球固定在托盘中心，fixed_mass、种子 0、1 ms。4×10000 帧，日志无丢失、无饱和。run/M1-first/summary.json，tilt±3、tilt±5 各子目录含命令、模型、轨迹、曲线、回放。末 2 s 的绝对最大值如下。

| 初始角 | 俯仰 °（<0.5） | 速度 m/s（<0.05） | 末段轮矩 N·m | 全程峰值 N·m |
|---|---:|---:|---:|---:|
| ±3° | 0.000620 | 0.00000984 | 0.0000589 | 1.693 |
| ±5° | 0.001028 | 0.00001506 | 0.0000976 | 2.831 |

M0 Studio 整车截图 run/setup/studio.png。下一条命令为 `./build/traybot test --stage M2 --headless`，固定底座验证。

## M2 固定底座、双轴和自由球通过

`./build/traybot test --stage M2 --headless --out run/M2-first`，830 mm fixed_mass，种子 0，1 ms。五初位均回中，但 +60 mm 首次异常在 65 ms，关节角加速度尖峰达 174.53 rad/s²。固定底座与世界焊接后出现 fork_left/stub_left、fork_right/stub_right 的零距摩擦（run/setup/contact-inspection.log）。按装配表仅为四对同轴配合面分配互斥碰撞位，保留其他碰撞与独立 238 对检查。没有更改增益、额定扭矩或装配尺寸。

`./build/traybot test --stage M2 --headless --out run/M2-seats` 五局通过（run/M2-seats/summary.json）。依次 ±X、±Y、对角的 15 mm 内持续 2 s 进入时刻为 1.154、1.154、1.698、1.698、1.677 s，均 <5 s。最大角加速度 7.192 rad/s²，最大球接触力 1.330 N。原始单轴最差 RMS 0.723 mm ≤2 mm，当前估计最差 RMS 0.739 mm，速度 0.0261 m/s。11/11 CTest 通过，见 run/setup/m2tests.log。下一步全释放低速 16 s 轨迹。

## M3 全释放首轮

`./build/traybot test --stage M3 --headless --out run/M3-first`。默认 H=830，fixed_mass，种子 0，启停 2/11 s，6/9 s 按 1 rad/s²、4 rad/s³ 进入左转和回到零偏航角速度。两局存活 16 s，但两局偏航 MAE 都约 0.597（要求 ≤0.1 rad/s）。标称速度 MAE 0.126，末秒 0.091 m/s，球 RMS 42.09 mm。首次低速失败原始数据在 run/M3-first/low/，标称见 nominal/。6 s 后两轮差模约 0.77 N·m，实测偏航仅 0.0034 rad/s。圆柱两端接触的转向阻力需验证。

### M3 排查与复测（默认高度，种子 0）

以下均为 `./build/traybot test --stage M3 --headless --out run/目录名` 的独立数据。每次仅改变所述项，原始调试快照在 run/tuning。所有 16 s 验收窗口不变。

- M3-yaw 按两边缘接触的摩擦矩给差模前馈 μMgw r/(2b)，b 为轮距。标称偏航 MAE 降至 0.0198 rad/s，但速度仍失败。
- M3-equilibrium 加入持续加速度对应的车身俯仰与轮矩平衡点，首次两局同时通过。但低速峰值 82.64 mm，标称车身角加速度达到 30.74 rad/s²，最大滑移约 0.09 m/s。
- M3-imp1 将 impratio 10 降至 1，标称滑移仍 0.074 m/s。M3-contact 仅将轮地 solimp 从 .95 .99 .001 改为 .55 .65 .001，标称滑移降至 0.0085 m/s。M3-ramp 将转向摩擦前馈的线性过渡由 0.01 放宽到 0.255 rad/s。摩擦系数未改。
- M3-gyro 用盘面陀螺补偿局部球速中转动项，低速球峰值 47.46 mm。M3-gain2 将球环 ωn/ζ 从 2.5/0.9 调为 2.0/0.85，低速 37.15 mm，标称仍 43.93 mm。
- M3-flat 依据平面 D 改用 s=x+Lθ 规划姿态和轮轴运动，三阶因果平滑，低速与标称峰值为 20.11/28.04 mm。M3-trans 加偏心平移力矩补偿，标称球 RMS 从 10.53 降至 9.43 mm。
- M3-c009 仅轮地 solref 时间常数由 5 ms 延至 9 ms，标称车身角加速度峰值从 10.24 降至 1.70 rad/s²。M3-c009-ramp 适应轮胎切向柔度将摩擦过渡改为 0.41 rad/s，标称偏航 MAE 从 0.0154 降至 0.00539。M1-c009 调整接触后观测到启动滑移使估计过冲，M1-align 将姿态初始化改为先积累 10 ms、一次校正再切入低增益融合。四组均通过，峰值 3.222 N·m。
- early-lowNom 低速/标称均通过，球 RMS 5.88/9.19 mm，峰值 24.11/24.32 mm。标称速度/偏航/末秒误差 0.00296、0.00539、0.00096。early-half 仅加 `--dt-ms 0.5`，两局仍通过。early-level 与 early-feedforward 分别加 `--tray-mode level`、`--tray-mode feedforward`，标称分别在 3.336/8.488 s 碰框。early-stress 加 `--stress`，3 m/s 和 2 m/s²，球 RMS 21.96 mm，峰值 64.96 mm。首轮结论待最终版本复核。

## M4 首轮

`./build/traybot test --stage M4 --headless --seed-range 0:19 --out run/early-M4` 20/20 通过（目标 ≥18）。圆盘 30 mm 内面积均匀，初始 ±1° 等概率，延迟 5～15 ms 离散均匀，偶数左转、奇数右转。球最差 RMS 11.225 mm、峰值 32.185 mm。下一步五档高度两立柱模式和两组 K 独立验证。

`./build/traybot sweep --headless --all-heights --both-modes --out run/sweep-01` 10 个配置、190 局动态测试，全部通过，峰值 3.578 N·m，无饱和。见 run/sweep-01/sweep.json 及各配置的 recomputed、defaultK 目录。固定底座没有轮端反馈，M2 每配置只做一组。各高度重算 K 标称球 RMS 9.19～9.61 mm。下一步实时窗口、回放与性能对照。

## M5 图形与运行时首测

- 根据本机 4WIDS_agv/docs/MESA_SETUP.md、docs/issues/CAPTURE_MEMORY_GROWTH.md、slam/docs/acceptance.md、climbot_sim 2026-08-27 归档核对。WSL 上的桌面程序在子进程启动环境选择已部署的私有 Mesa 25.2.8，核验实际 GL_RENDERER、进程映射、构建收据。没有改动系统库和其他工程。原生 Linux 保留正常驱动。
- `./build-ui/traybot demo --out run/gui-first --speed 5 --screenshot` 物理记录与无窗口相同，但 mjr 逐件绘制只有 8.31 FPS。去阴影约 21 FPS。隔离检查 run/setup/rendercheck.log 显示 90 几何体约 35 ms，减少到 29 件约 10 ms；单独改抗锯齿、去轨迹未解决。保留 `--renderer native` 对照。默认沿用 mjv 场景、MuJoCo 相机和物理状态，以 OpenGL 实例化提交同类几何体，加上跟随车身的投影阴影。图形依赖仅 GUI 构建启用。
- `cmake --build build --target clock_step` 后将 `LD_PRELOAD="$PWD/build/libclock_step.so"` 仅用于测试进程。`./build/traybot demo --speed 1 --headless --out run/clock-checked` 与 `./build-ui/traybot demo --speed 1 --out run/gui-clock` 各模拟 CLOCK_REALTIME 后跳 3 秒。真实耗时 16.000095/16.000072 s，图形 60 FPS，RTX 5080 D3D12，回放逐帧等同正常时钟。测试没有改主机时钟。下一项为连续窗口内存观察和多次性能验收。

- 20/20 CTest 通过。run/setup/alloc.log 中独立运行 `./build/allocation_test`，16,000 步控制、估计、物理、评分的 C++ new、链接期 malloc 包装与 MuJoCo 分配钩子计数均为 0。队列压力测试 100,000 帧，逐帧检查内容和所有权。两个不同几何中心的光幕位图和历史相同，控制输出逐次相同。

### WSL 窗口稳定性与交互复核

- `./build-ui/traybot replay --run run/gui-clock --speed 0.1 --out run/soak-160` 使用 RTX 5080 D3D12，共显示 9584 帧，160 s 内平均约 59.9 FPS，含启动最低滑动秒 43 帧，帧间隔 P99 为 19.67 ms。run/soak-160/display.csv 中 2 s 后进程 RSS 最大与最小均 205096 KiB。该观测限于本次时长和 Linux 进程，不能排除更久运行或宿主显存增长。
- `bash run/setup/input-test.sh input-1` 通过窗口 ID 和进程号定向发送测试按键。15 s 前进、左转、松键和倒车无碰框或倒地，峰值球偏距 29.01 mm。`./build/traybot replay --run run/input-1 --verify --out run/input-1-verify` 重新积分 15000 帧无差异。轮询漏掉部分短按，改为 GLFW 按下回调与长按状态分开处理。SDL2 检查 `./build-ui/traybot drive --input gamepad --duration-s 1 --out run/gamepad-1` 提示没有可用手柄，未测实体输入。

- `./build-ui/traybot bench --out run/bench-01` 各预热一次，正式 5 次。无记录、带异步记录、GUI 实时平均倍率分别 105.79、103.69、0.999995。每局 16 s，RTX 5080 上平均约 60 FPS，最低滑动秒 59 帧。全部记录逐帧相同，无丢失。基准增加 GPU 软件后端拒绝、滑动秒 30 FPS 下限，实时倍率另用 1±1% 检查。
- `bash run/setup/input-test.sh input-2` 复测短按，742 ms 暂停、单步一次至 743 ms、恢复，两张视图 run/input-2/view-8741.png 和 view-9601.png，重新积分 run/input-2-verify/ 逐帧一致。`./build-ui/pad_tests` 通过 SDL2 虚拟手柄左摇杆和拔线，行驶 5 s 时断开，峰值速度 1.276 m/s，峰值偏航 0.616 rad/s，末秒 0.00143 m/s，球峰值 25.83 mm。虚拟手柄不是实体测试。
- `./build/traybot test --stage M3 --headless --seed 0` 分别加 `--edge-error 0.1`、`--drop 0.1` 和 `--jitter-ms 5`，见 run/noise-*/summary.json。标称球 RMS 分别 9.22、9.30、9.36 mm，低速与标称均通过。抖动时丢弃 382 个迟到样本。额外 `--drop 1` 无有效观测，60 ms 开始限速，全程保持平衡，标称速度 MAE 1.2 m/s，判为失败，未将无测量的感知误差记为零。
- 状态误差窗口按积分前的 t 严格取左闭右开，新增轴心加速度包络计时、各电机即时可用力矩余量、每次光幕采样的 320 位遮挡信息和每次起步的 qpos/qvel。增加初态无穿透、摩擦、连接关系与四对配合面碰撞掩码检查。下一项为窗口重置与换高、独立构建复测。

### 复位与继续改善球的偏距

- `bash run/setup/rebuild-test.sh rebuild-1` 全释放 0.5 ms，825 ms 暂停、单步至 825.5 ms，1.142 s 按 R。下一局 0.9275 s 时切换高度。两局终止皆为 reset 与失败，第三局 780 mm fixed_mass 16 s 通过，球峰值 25.07 mm。三份 `replay --verify` 在 run/verify-run-rebuild-1*，无差异。发现 R 使用米换算毫米时末位漂移，已改为保留配置原值。Clang 18 AddressSanitizer 和 UndefinedBehaviorSanitizer 19 项（排除另行验证的分配钩子）与 M3 两局通过，见 run/setup/san-*.log 及 run/san-m3。追加同种子和抖动重置、任意高度、隐藏扶正、部分缺测测试后，Release 24 项通过。
- `./build/traybot test --stage M3 --headless --out run/center-0` 确认标称 Y 峰值 24.186 mm 出现在约 7 s，偏航建立时盘面横滚滞后。仅在前馈与闭环计算指令法向的横滚角速度，给定角速率乘原 PD 阻尼增益，未对量化测量作差分。run/center-bank 标称 Y 峰值 12.360 mm，球 RMS 9.191 降至 7.221 mm。低速 Y 峰值 5.821 降至 3.054 mm。下一项为分项验证纵向轴心加速度补偿。实验源码与数值保存在 run/tuning。

### V1 控制参数冻结

2026-12-20，依据起步、制动、入弯轨迹改动前馈。见 run/tuning/pilot.py、lead、pivot、roll、bank2、cross、timeconst 等独立参数实验日志与 tsv，未改变运动要求、传感周期或评分门槛。单纯给纵向前馈正的相位超前，+45 ms 时低速峰值从 24.1 增至 27.7 mm，舍弃。默认高度按 0.18 m 的等效臂长补轴心转动，低速峰值降至 16.9 mm，0.36 m 时反而为 23.9 mm。最终用实际高度和质量矩阵计算等效臂长 hO−r−L，乘规划俯仰角加速度，不使用未来参考。依据指令计算俯仰目标关节速度和横滚速度，后者系数 1.75。三阶参考滤波单级时间常数由 85 ms 调至 120 ms，折中交互延迟和峰值，保留原 LQR、反馈增益与额定力矩。

`./build/traybot test --stage M3 --headless --out run/center-nominal` 两局通过，低速 RMS/峰值 2.301/8.187 mm，标称 3.312/8.778 mm。run/center-seed 20/20，run/center-stress 3 m/s 通过。新建 build-v1-core 和 build-v1 重跑，纯控制 7/7，完整无窗口 24/24，见 run/v1/logs。无环境变量与可用 PATH 也能通过 M3，回放摘要相同。首次桌面干净构建发现曲线坐标范围引用循环外变量，按历史负向最小值自动决定坐标范围，已修正。桌面重建目录为 build-v1-window。

`BIN=./build-v1/traybot bash tools/acceptance.sh run/v1/tests` 共 26 条命令均返回预期状态，含 100% 丢帧验收必败的反例、五档两模式、压力、积分半步、回放和不限速基准。命令与实际退出码见 run/v1/tests/logs。下一步复核 GUI 及生成汇总。用户已明确要求 V1 冻结后继续 Roadmap 第 2 节线性 MPC，之后两版均测试上坡、下坡与起伏路。实体手柄暂缓。

### V1 交付复核

- 2026-12-20，`build-v1-window` 全新 Release GUI，25/25 CTest 通过。`./build-v1-window/traybot demo --speed 1 --height-mm 830 --screenshot --out run/v1/demo830` 与 `./build-v1-window/traybot bench --out run/v1/realtime` 通过。RTX 5080 D3D12，1440×900，正式五局平均约 60.05 FPS，最低滑动秒 59，RTF 0.999996。无窗口不限速 107.08×，异步记录 104.75×。记录均相同，日志丢失 0。
- 用 build-v1/libclock_step.so 注入进程内后跳 3 秒，run/v1/clock RTF 0.999994，逐帧一致。用 `GUI=./build-v1-window/traybot bash tests/rebuild.sh v1/rebuild` 和 `GUI=./build-v1-window/traybot bash tests/input.sh v1/drive` 验证暂停、半步单步、重建、改高度、驾驶、两组截图。两次重置按失败记录；同高度重置模型摘要一致，780 mm 新局峰值 8.705 mm 通过，键盘自由行驶 15 s 峰值 10.14 mm。各段回放重新积分无差异。虚拟手柄测试见 run/v1/logs/pad.log，断开后末秒速度均值 0.00261 m/s。未连接实体手柄，不推断实体通过。
- `python tools/curves.py run/v1/tests run/v1/demo830` 282 组图。`python tools/v1_report.py run/v1` 生成 [验收表](run/v1/report.md)，包含全部 20 个种子和所有高度。十组动态共 190/190，轮矩最差 3.57775 N·m，最小余量 0.42225 N·m，最大轮滑 0.01458 m/s。选型包络越界与接触建立瞬态见报告。标称 level / feedforward 分别于 3.384 / 8.356 s 碰框，共同窗口内 RMS 42.496 / 5.437 / 2.810 mm，闭环完整 RMS 3.312 mm，半步差 −0.0243 mm。默认 M3 已满足全部门槛，结论仅限模拟。
- `GUI=./build-v1-window/traybot bash tools/video.sh run/v1/demo830 run/v1/media/full` 同样导出 kinematics（--illustrate）及两组速度的 level、feedforward 失败实录，共 6 部 MP4，30 FPS，已逐帧解码。V1 原生程序摘要见 run/v1/native.sha256。原始 results 校验未变。V1 实施完成，保留此版本进入 V2。

## V2 闭环预测与首次直行

`python tools/identify.py run/v1/tests/M3/nominal run/v1/tests/M3/low run/v1/tests/M4/seed11 run/v1/tests/stress/stress` 的拟合见 run/v2/identification.json。10 ms 偏航跟踪系数约 0.017，指令差分系数约 1.05，标称一步预测 RMS 由 0.00482 降至 0.00085 rad/s。闭环车身由离散 Ad、Bd、K 与规划三阶滞后线性化。保持 V1 内环，重构后 run/v2/first/classical 同种子标称回放逐帧相同。C++ 固定 40 步、4 个插值节点共 16 个变量的凸 QP，用消去独立非负松弛后的活动集牛顿法，预分配、热启动、限迭代。另有解析最优点与非有限值测试。

`./build-v2/traybot test --stage M3 --headless --controller mpc --maneuver straight --out run/v2/first/straight`，首轮标称球 RMS 9.56 mm，但速度 MAE 0.41839 m/s，停车 MAE 0.159，失败。1598 次求解均收敛，P99 约 105 µs。轨迹在 2.3 s 时参考已 0.09 m/s，下发只有 0.0212。原因是对已整形的下一拍速度目标再应用静止端点刹停距离，限速过早。改为只对速度边界计算刹停距离，运动目标受加速度和加加速度约束。保留 run/v2/first/solver.cpp 与失败数据。

- `./build-v2/traybot test --stage M3 --headless --controller mpc --maneuver straight --out run/v2/straight02` 速度 MAE 0.00360，停车 0.00116，两局通过。run/v2/turn02、m202、brake02、slalom02、stress02 分别为转向、固定底座、急停、换向与压力。各自通过，但标称球 RMS 4.247 mm，比 V1 的 3.312 mm 高。`python tools/prediction.py run/v2/turn02/nominal run/v2/brake02/nominal` 计算 10/400 ms 时域预测误差，标称 0.935 / 4.790 mm，急停 0.966 / 6.731 mm。
- 原本将恒加速度预测直接截到速度上限，造成预测加加速度瞬变。改为在可用的制动距离内平滑趋近限值。run/v2/forecast 的标称最大预测加加速度松弛从 75.81 降至 0.1735 m/s³，实发仍走单独的硬限幅。待按球误差和关节加速度选择代价权重。

### V2 参数与实测

- 40 步线性预测、4 节点，V1 内环和执行器保持。参数分组对照在 run/v2/tune/{position,speed,slew,gyro,robust,strong}.tsv。最终球位尺度 9 mm、速度 38 mm/s、相邻法向修正 5 mrad。先离线 run/v2/weights，再 `./build-v2/traybot demo --headless --speed 1 --controller mpc --out run/v2/clock`。异步求解 1598 次，P99 233 µs，RTF 0.999995，逐帧等于离线。1 µs 强制预算实验 run/v2/deadline 全部 1598 次超时，回退完成 16 s，RMS 3.312 mm。`replay --verify` 只恢复提交与超时事件，16,000 帧相同。
- `cmake -S . -B build-v2 -G Ninja -DCMAKE_BUILD_TYPE=Release -DTRAYBOT_GUI=OFF -DBUILD_TESTING=ON`，`cmake --build build-v2 --parallel`，`ctest --test-dir build-v2 --output-on-failure` 28/28。热路径分配三项计数为零。工程中的控制器实现、约束、速度边界和复测方法见 [MPC 说明](docs/MPC.md)。
- `BIN=./build-v2/traybot bash tools/mpc-acceptance.sh run/v2/final/tests` 25 条命令通过，含 190/190 批测、20/20 扰动及成对直行、弯道、急停与换向。V1 的两组标称自动轨迹与冻结版逐帧一致。V2 标称低速/正常 RMS 2.531/2.784 mm，峰值 8.004/8.695 mm；M4 最差 RMS 6.403 mm、峰值 32.319 mm；3 m/s 压力 5.214/11.347 mm。标称换向峰值从 14.193 降至 12.734 mm。急停从 25.107 增到 25.821 mm，未宣称全面优于 V1。400 ms 预测误差标称 4.213 mm，急停 6.729 mm。下一项为 V2 窗口基准及从实体碰撞几何生成坡道、起伏路、凸台、凹槽和凹坑的对照。
- 全新 `build-v2-window` Release GUI，29/29 测试通过。`./build-v2-window/traybot bench --controller mpc --out run/v2/final/realtime` 正式五局 RTF 0.999995，平均 60.05 FPS，最低滑动秒 59，5/5 与离线回放相同，无超时、过期或日志丢失。run/v2/final/media/mpc.mp4 已解码验证，279 组曲线与 [V2 对照报告](run/v2/final/report.md) 已生成。V2 平地阶段完成。保留 build-v1*、build-v2* 及两份源包，接着验证上坡、下坡、连续起伏、小凸台、凹槽及凹坑。
