# 自己开车

先[编译桌面版](../README.md#桌面版)，再进入 `TrayBot-C/`。建议从场地中心用标准档熟悉方向和刹车。下列三条任选一条。换车时保留同一档位和起点，便于感受差异。

~~~bash
./build-ui/traybot drive --hardware d250 --controller mpc22-448 --terrain arena --input keyboard
./build-ui/traybot drive --hardware d250 --controller mpc22-448 --terrain arena --input gamepad
./build-ui/traybot drive --hardware d250 --controller sac-drive --terrain arena --input gamepad
~~~

[800 场仿真](D250-Milestone.md)中，V2.2 的 `mpc22-448` 更接近目标转向，球更靠近盘心。纯强化学习的 `sac-drive` 在横坡换边时更少提前结束。两套都能直接跑原生程序。要比较旧版，可把控制器名换成 `mpc21`。

## 运动档和起点

下面的命令从场地中心进入运动档，窗口显示 `V2.2 / 448` 和 `SPORT`。在末尾追加 `--spawn slope` 可以从坡道起点出发。

~~~bash
./build-ui/traybot drive --hardware d250 --controller mpc22-448 --terrain arena --input gamepad --drive-profile sport
~~~

如果更看重起步和收杆响应，可选保留的快响应试驾档 `mpc22-fast`，窗口显示 `V2.2 / FAST`。运动档起步到 1 m/s 提前约 60 ms，转向响应基本没变，但在连续单轮台阶反打和老开发道路上有少量退步，暂不取代 `mpc22-448` 作为主版本。详见[同一组摇杆输入的复测结果](V22-Fast.md)。

~~~bash
./build-ui/traybot drive --hardware d250 --controller mpc22-fast --terrain arena --input gamepad --drive-profile sport
~~~

新驾驶记录使用[双轴 ±25° 关节目标](../reference/drive-v22-limit/README.md)，机械限位仍为 ±30°。V1、V2、V2.1、448、FAST 和沿用公共伺服的控制器一起生效。直接给力矩的策略没有这层目标，独立伺服的学习策略保留原有动作范围。回放读取录制时的参数，旧记录继续使用当时的 ±20°。

[驾驶场地图](V21.md#车道与难度)列出 11 个起点。按 Tab 或 Shift + Tab 切换，手柄用 RB 或 LB。按 R 或手柄 A 从当前起点重开。切换和重开都会结束本局，旧记录保留。使用 448、FAST、`sac-drive` 或下文的学生模型且没有指定驾驶时长时，碰框后会留在最后一帧，方便看清原因。

## 窗口操作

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
| - / =，F1，F12 | 减速或加速，查看键位和剩余力矩，保存 PNG。回放可拖动进度条 |

按 F12 会把当前画面保存到本局目录。首次截图以仿真毫秒数命名，后续截图另加序号，暂停换视角时也能分别保存。手动截图失败时，终端显示文件名和原因，驾驶继续。用 `--screenshot` 或 `--frames` 批量导出时，写盘失败会返回非零退出码。

`drive` 的键盘和手柄都支持 `--drive-profile standard|sport`。默认 `standard` 档的指令上限为 ±1.2 m/s 和 ±0.6 rad/s。`sport` 档直行可请求 ±1.9 m/s，原地转向可请求 ±2.0 rad/s。行进中根据速度和加减速状态收小转向请求，匀速 1.9 m/s 时约为 ±1.0 rad/s。松杆后平滑减速，建议预留 4 秒观察停车。两档均使用原有连续力矩限制。参数见 `traybot.json` 的 `motion` 和 `sport_drive`，实际档位随配置写入记录。

在 `drive --input gamepad` 窗口中，驾驶和调镜头可以同时进行，暂停时也能调镜头。右摇杆、扳机和视角按键只作用于显示。引导见 F1，操作统计见 `graphics.json` 的 `gamepad_camera`。回放保留车辆运动和驾驶指令，镜头可以重新选择。

`--speed` 设置仿真时间倍率，接受 0.1、0.25、1、5、10、unlimited。快放尽力执行，不跳物理步。自由驾驶可用 `--duration-s` 指定时长，默认 600 s，长时间高频记录需留磁盘空间。驾驶窗口失焦会将键盘指令归零。

### WSL 里有多个手柄

若已配置相邻的 `gamepad` 项目，先用 `gamepad start` 和 `gamepad status` 核对连接。若同时有多个虚拟手柄，可在启动命令前加 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e` 只选 Xbox，或加 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x37d7/0x2502` 只选本机实测的飞智设备。其他设备请核对自己的 ID。

## RL-2R3 纯 SAC 手柄试驾

`sac-drive` 使用 [RL-1 底盘](RL1-Chassis.md)和 [RL-2R3 托盘](RL2-Tray.md)。窗口显示 `RL2R3 / SAC`，仅供 D250 的 `drive` 与回放复核使用，脱离 Python 独立运行。策略以 50 Hz 输出底盘与世界系云台目标，经 500 Hz 独立伺服与公共 8 / 4 N·m 限幅驱动，启动时自动校验两份归档权重的 SHA-256，并在 `manifest.json` 记录校验和，支持 `replay --verify` 逐字节复现。

~~~bash
./build-ui/traybot drive --hardware d250 --controller sac-drive --terrain arena --input gamepad --drive-profile sport
./build-ui/traybot drive --hardware d250 --controller sac-drive --terrain arena --input keyboard
~~~

## V4.1 手柄试驾

想比较停车后的云台摆动，先试 `dagger41-quiet`。同一条飞智输入回放中，驻车降增益把横滚角均方根从 0.314° 降到 0.046°。这种处理也会影响动态路测，详见[驻车对照](V41-Idle.md)和[两种策略的复测](V41-Dual.md)。

~~~bash
./build-ui/traybot drive --hardware d250 --controller dagger41-quiet --terrain arena --input gamepad
./build-ui/traybot drive --hardware d250 --controller ppo41-quiet --terrain arena --input gamepad
~~~

| 参数 | 驾驶策略 |
|---|---|
| `dagger` | V4 的[模仿学习模型](../reference/rl-e25g/bounded-1249002.npz)，保留作对照 |
| `dagger41`、`dagger41-quiet` | V4.1 模仿学习，后者在车和球接近静止时逐渐降低球位和球速反馈 |
| `ppo41`、`ppo41-quiet` | 从同一份 V4.1 权重用强化学习微调 16 批，后者也启用驻车降增益 |

这些入口仅供 D250 的 `drive` 使用。策略以 200 Hz 请求四路力矩，与其他控制器共用执行器限制。运动档下仍可能碰框。PPO 驻车版的三颗训练种子中，有两颗在 128 秒内漂移超过 50 mm。

## 无手柄时使用 ROS 2 键盘

WSL 上另装 Jazzy 的 `teleop_twist_keyboard`、`rclcpp`、`geometry_msgs`、ament 和 Ninja。在 `TrayBot-C/` 下打开两个终端。第一个终端会编译独立桥并打开窗口，第二个终端保持焦点。

```bash
bash tools/ros2-drive.sh --controller mpc21 --stabilization recovery --terrain arena
# 第二个终端
bash tools/ros2-drive.sh keys
```

在第二个终端用 `i` 前进，`,` 倒车，`j / l` 左右转，`u / o` 边走边转，`k` 立即清零指令，Ctrl+C 关闭键盘节点。窗口内仍用空格暂停、R 重置、Esc 退出。终端不报告松键，单次点按最多保持 750 ms，连发后停键最多保持 250 ms。停车请按 `k`。暂停和重置后需要新指令。

桥只订阅 `/traybot/cmd_vel` 的 Twist，要求恰有一个发布者。使用相同 ROS_DOMAIN_ID，避免其他节点向该话题发指令。线速度 x 和角速度 z 按所选档位截幅，之后沿用原有指令处理。桥断开、命令过期或检测到发布者数量异常后输入回零。记录的 `inputs.csv` 是送入仿真的指令，回放不依赖 ROS。普通构建和原有手柄、WASD 用法不变。

也可把第一条命令中的 `--controller mpc21 --stabilization recovery` 换成 `--controller ppo41-quiet`。输入记录和逐帧回放见[测试指南](Testing.md#回放与记录)。

## WSL 图形和时钟

桌面版默认优先使用 NVIDIA。可用 `MESA_D3D12_DEFAULT_ADAPTER_NAME` 指定适配器。WSLg 下程序会查找 `~/opt/agv-mesa-25.2.8/install`，只对本进程加载相应驱动。路径和补丁见[私有 Mesa 安装说明](Restore.md#wslg-的私有-mesa)。没有安装时使用系统 GL，也可以显式设置 `TRAYBOT_MESA=system`。

仿真按整数微秒调度，显示、性能计时和看门狗用单调时钟。下面的时钟回拨只影响本次启动的进程。内存测试会比较 300 秒零输入驾驶与 300 秒原速回放，记录进程内存。如果能调用 `nvidia-smi`，还会记录整卡显存。请留出显卡和 CPU 资源，准备好 NumPy 与 Matplotlib。

~~~bash
cmake --build build --target clock_step
LD_PRELOAD="$PWD/build/libclock_step.so" ./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8 --out run/my-clock
./build/traybot replay --run run/my-clock --verify
bash tools/display-test.sh run/my-display
~~~

### 连续驾驶与坡道往返

以下补测需要 X11 或 WSLg、`xdotool`、NumPy 与 Matplotlib。Ubuntu 可用 `sudo apt-get install xdotool` 补装按键工具。程序只给本次启动并核对过进程号的 TrayBot 窗口发按键。两版依次运行，每版 120 s，在平地完成前进、倒车、左右绕圈、连续转向和停车。测量期间请保持窗口可见，避免额外键盘输入。第二条命令原速回放刚录制的 V2 轨迹并比较内存，第三条用 FFmpeg 导出视频。

~~~bash
python3 tools/drive_endurance.py run/my-drive
bash tools/display-test.sh run/my-moving run/my-drive/v2 run/my-drive/v2-device.csv
bash tools/video.sh run/my-drive/v2 run/my-drive/v2-drive
~~~

坡道驾驶补测使用相同的窗口环境。两版各在 8° 上坡与下坡途中停车再起步，然后倒车返回。另测 8° 上下坡叠加 10 mm 颠簸的连续往返，核对两次经过左右坑的实际轮迹。每次往返过程中都不复位。

~~~bash
python3 tools/drive_return.py run/my-round-trip
bash tools/video.sh run/my-round-trip/route/v2 run/my-round-trip/v2-return
~~~

检查每局的 `graphics.json`、`display.csv` 和 `metrics.json`。原速运行时，全程平均和任意连续一秒都要达到 30 帧，实时倍率应在 0.99～1.01 之间。
