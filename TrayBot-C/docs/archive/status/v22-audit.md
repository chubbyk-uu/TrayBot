# V2.2 控制分配、评测与代码复查

[历次交接](README.md) · [当前进度](../../../STATUS.md)

## V2.2-B / C 云台前馈与联合验证 · 2026-12-21

本轮控制试验结束。默认控制器仍为 V1，单独指定 `--controller mpc21` 仍运行 V2.1。D250、每轮 8 N·m、云台每轴 4 N·m，原速度指令和验收窗口不变。全量最高 2,399/2,619，尚未达到 93%。[试验记录与复测命令](../../WheelAllocation.md)和[配对指标](../../../reference/d250-wheel-study.json)随源码保存。实验目录仍为 `z=run/v22a-72R3JSbC`。

- 轮端拆分对照见 `damping-*`、`distribute-*`。仅补偿比仅分配多通过 16 场开发工况，但 16 条标准混合路的平均球距 RMS 从 V2.1 的 4.55 增到 5.10 mm。云台前馈直接叠加到力矩的两版，在 236 场开发对照里与轮端联用均从 205 降到 202。改在盘面参考受限前补偿后通过 204。见 `b1-*`、`b2-*` 和 `b3-*`。
- 用 `python tools/model_study.py coupled --baseline "$z/nominal" --full --tmp /dev/shm --jobs 12 --exe "$z/b3" --out "$z/coupled-full"` 跑联用版，2,394/2,619，新增 23、退步 12。常规 567/567，标准混合路 16/16，平均球距 RMS 4.53 mm。倾角越界 57、碰框 22。联用时有入段记录的非平地工况最大速度差 0.02887 m/s，平均增加 0.00015 m/s。轮端版同组实测速度完全一致。
- 两批新随机路况各 480 场。生成种子 2026122102 和 2026122103。两批合计，V2.1 通过 719/960，轮端和联用各通过 736/960。两种方案均净增 17 场，稳球精度没有一致改善。第一批见 `independent/`、`coupled-independent/`，第二批见 `fresh-allocation/`、`fresh-coupled/`。最终程序共重算 209 个工况与版本组合，覆盖所有翻转和标准混合路，见 `verified-a.json`、`verified-c.json`、`verified-joint.json`。
- `bash "$z/motion.sh" allocation "$z/motion"`，另跑 `pivot`、`coupled`。三组 M3 直行、转弯、制动、蛇形均通过。标称转弯球距 RMS/峰值分别为 1.794/5.738、1.673/5.686、1.673/5.686 mm，门槛 30/100 mm。M4 种子 0～19、1 和 0.5 ms 下各 20/20，门槛 18/20。核对 150 条回放后清理可重建的逐帧记录，保留指标和摘要，见 `motion-verified.json`。接口自测通过。用 `cmake --build build --parallel` 和 `ctest --test-dir build --output-on-failure --parallel 4` 复测，桌面版换用 `build-ui`。无窗口 117/117、桌面 121/121，见 `logs/final-ctest-*`。本轮未改图形或手柄，未做实体试驾。
- 提交前按[工程手册的四组示例](../../../README.md#在同一条路上对比-v21-和-v22)复测 12°、20 mm 高差、1.2 m/s 路线，种子 0。四组全过，联用版 16,000 帧重积分一致。逐组指标在 `run/compare-v22-5FwY3q8i/`，命令、日志和回放核验结果在 `run/publish-MD4h7JaT/`。

下一条可直接复现的命令为 `./build/traybot road --headless --controller mpc21 --control-study allocation --terrain route --grade-deg 16 --relief-mm 15 --length-m 6 --target-mps 1.6`。本机复跑速度 MAE 0.10331 m/s，超过 0.10 m/s，返回 1。去掉试验开关后 V2.1 为 0.09664 m/s，返回 0。两份回放摘要均与全量一致，见 `$z/last/`。后续可从这个速度退步和标准混合路的球距退步继续分析。未启动 V3 训练。

## V2.2-A 轮端分配 · 2026-12-21

从 `915a406` 冻结 V2.1，证据目录 `z=run/v22a-72R3JSbC`。复验上一轮 8° 路线，16,000 帧一致。用 `python tools/hardware_study.py --hardware d250 --wheel-nm 8 --jobs 16 --tmp /dev/shm --exe "$z/traybot-base" --out "$z/nominal"` 复跑全量基线。复制到实验目录的程序需要设置 `export LD_LIBRARY_PATH="$PWD/.deps/mujoco-4.2.0/lib"`，首次漏设导致动态库加载失败，未计入仿真。新跑的 2,619 场模型与轨迹合并摘要匹配 `reference/d250-torque-v2.json` 的 8 N·m 组。通过 2,383 场，常规 567/567，16 条 1.2 m/s 混合路全过。

从上轮同摘要的 `run/audit2-20261221/nominal-final` 复跑全部 236 场失败，首轮表格在 `$z/diag/failures.csv`，两次复跑的冲击片段逐一核对相同后，只保留了 `$z/failures/` 下的副本。命令为 `python tools/wheel_diagnosis.py --baseline run/audit2-20261221/nominal-final --out "$z/diag" --tmp /dev/shm --jobs 8 --exe "$z/traybot-base"`。83 场仅速度失分的工况中 72 场主要低于指令。60 场倾角越界里，首项不可挽回的失分前 150 ms 内全部出现轮矩裁剪，55 场出现双轮同时离地。时间窗按各局首项失分对齐，并非一律以越界时刻为零点。

第一版在 448 场开发样本中从 212 场降到 205 场，新增 3、退步 10。另一组用种子 2026122111 生成 240 场，180 → 177。证据见 `$z/a1test`、`$z/dev` 和 `$z/a1dev`。加入车速与俯仰恢复后有 5 条混合路线退步。再按较弱一侧的承载调整补偿，开发组通过 228、182 场。详见[轮端与托盘联动试验](../../WheelAllocation.md)。

冻结轮端版后运行 `python tools/model_study.py allocation --baseline "$z/nominal" --full --tmp /dev/shm --jobs 12 --exe "$z/frozen" --out "$z/full"`，2,399/2,619（91.60%），距离 93% 还差 37 场。常规 567/567，16 条标准混合路全过，但平均球距 RMS 从 4.55 增到 4.91 mm。用 `--independent-seed 2026122102` 替换 `--baseline "$z/nominal" --full`，6 个并发，输出 `$z/independent`。V2.1 和轮端版分别通过 362 和 372 场。最终程序重算其中和原清单共 81 场，包含全部结果翻转的工况，模型和回放摘要一致，见 `verified-a.json`。另用同一程序复跑 236 个基线失败，更新后的诊断表和保留片段在 `$z/failures`。

## 六项审核补修 · 2026-12-21

从 `eed5ff6` 开始，先复验上轮 V2 驾驶记录，120,000 帧一致。原始问题的复现记录在 `run/review-six-T3ZRyOJm/`，修复后的数据在 `run/six-fixes-KSvIYpCT/`。本轮未改控制器、机械参数或评分门槛。

- `HARDWARE=base MPC=mpc bash tools/mpc-acceptance.sh "$z/base"` 和 `env -u HARDWARE MPC=mpc21 bash tools/mpc-acceptance.sh "$z/default"` 各通过 25/25 条命令。两批各 295 份模型配置的轮半径分别为 110、125 mm。每批 6 次回放直接读取记录配置。M4 种子 0～19，1 ms 和 0.5 ms 均通过 20/20，门槛为 18/20。标称转弯的球距 RMS 和峰值分别为原车 V2 的 2.78、8.70 mm，D250 V2.1 的 1.79、5.74 mm，门槛为 30、100 mm。
- 原先暂停截图会覆盖，写盘失败会中断驾驶。运行 `bash tests/input.sh six-fixes-KSvIYpCT/final/input`，暂停在 389 ms 换视角，得到两张不同的图。第三张故意让同名目录占用文件路径，终端报告原因，随后仍保存了两张图。全程 15 秒无丢指令或丢日志。命令行指定的截图和帧导出遇到无写权限均返回 2。见 `final/input-window.log` 和 `final/logs/bad*`。
- 连续按键试验覆盖调高后重置、调低后切车道、切车道后调高、重置后切车道。每次只排入第一条重启请求，Esc 仍可关窗。见 `logs/keys` 和 `rebuild/`。使用脚本和模拟按键，未测实体手柄。
- `--out` 和 `--frames` 用无斜杠、单斜杠及三个末尾斜杠均能导出单帧。时长为零的合成记录即使指定极小结束时间也会被拒绝。1、2、4、8、16、32 字节的显式对齐分配均通过。见 `logs/final-exports`、`final/logs/zero*`、`logs/probe`。
- D250、V2.1、种子 0，8° 连续路段运行 16 秒，RTX 5080 平均 60.05 FPS，最低滑动秒 59 帧，实时倍率 1.000，达到 30 FPS 和 0.99～1.01。16,000 帧重积分一致。见 `final/motion/` 与 `final/replay/replay.json`。
- 用 `cmake --build build --parallel` 和 `ctest --test-dir build --parallel 4 --output-on-failure` 验证无窗口版，桌面版换用 `build-ui`。分别通过 110/110 和 114/114。见 `logs/final-ctest-*`。最终程序复核两批各 279 份回放及另 11 份记录，结果见 `base-verified.json`、`default-verified.json`、`other-verified.json`。核验后清理可重建的逐帧文件，保留输入、配置、摘要、截图和最后两次窗口实录。本轮约 121 MiB。

下一条复现命令为 `./build/traybot replay --verify --run run/six-fixes-KSvIYpCT/final/motion`。在新机器上可先用 `./build-ui/traybot demo --controller mpc21 --hardware d250 --terrain route --grade-deg 8 --speed 1 --screenshot` 生成记录，再对输出目录执行回放。

## 审核复查 · 2026-12-21

本轮以 `c9833b5` 为对照，详见[逐项处理结果与复测方法](../../AuditFollowup.md)。本机证据在 `run/audit2-20261221/`，可随仓库带走的配对结果在 [reference/d250-audit-study.json](../../../reference/d250-audit-study.json)。已完成当前能执行的复查。保留 D250、每轮 8 N·m、云台每轴 4 N·m。没有启用限速保护或改变地形、倾角和评分门槛。

- 用上轮 `run/review-20261221/ui` 复验，16,000 帧相同。V2.1 的原清单通过 **2,383/2,619**，常规组 567/567。模型与回放摘要逐条匹配。按步首对齐局部跟踪误差后有 2,611 场局部统计变化，整段跟踪与判定均不变。全量路测之后又修复了离线回放取出迟到结果的时刻，最终构建抽查 205 场，包含试验中所有翻转场次，均与各自记录一致。见 `nominal-final/`、`reference-check.json`、`cross-version/` 和 `final-check.json`。
- 默认 830 mm、固定立柱质量。1 和 0.5 ms 步长下，M1 各 4/4、M2 各 5/5。M3 低速、标称与半步长闭环通过，水平和前馈对照均失败。标称球距 RMS 1.794 mm、峰值 5.738 mm，门槛 30、100 mm。速度和偏航误差 0.00408 m/s、0.00270 rad/s，均低于 0.1。末秒平均绝对速度 0.00454 m/s，门槛 0.05 m/s。直行、转弯、制动、蛇形共 8/8。M4 种子 0～19 通过 20/20，要求 18/20。见 `M1-*/`、`M2-*/`、`m3/compare.json`、`maneuver-*/`、`m4/outcome.json`。
- 5 组各 708 场的试验均使用同一对照，默认通过 672。姿态估计、饱和梯度、冲击恢复、偏航预测、转向调节分别通过 672、673、675、670、673。另用种子 `2026122101` 对 3 组正收益方案重跑 480 场。三次对照的轨迹摘要相同，默认通过 367，梯度、冲击和转向分别通过 367、366、365。保留默认控制。见 `observer/`、`gradient/`、`impact/`、`yaw/`、`steering/`、`holdout*/`。梯度试验最初在汇总时引用了已移出的变量，原始两组各 480 行均已完成。修复后用 `logs/recover.py` 核对逐项命令、型号、种子和记录摘要，重建汇总。8 组结果再由 `logs/summary.py` 从逐场记录复核。
- 驾驶 120 秒时，V2 第 1,325 次决策的预测源时间和离线回放错开一拍，物理结果相同。旧对照在 `endurance/v2-early-verify/rerun/mpc.csv`。修复后 V2、V2.1 各 12,000 次预测与动作逐项相同。V1、V2、V2.1 最低滑动秒为 57、53、59 帧，实时倍率均约 1.000，满足 30 FPS 和 0.99～1.01。见 `endurance/report.md`、`verified-delayed.json`。三次均使用键盘脚本。SDL 虚拟手柄通过，四个 XInput 槽位均返回 1167，未测实体手柄或跨屏分数缩放。
- WSLg、RTX 5080。8° 连续路段和回拨 3 秒的演示各 16 秒，最低 57、59 帧。实时和回放各 300 秒的零输入长测最低 59、58 帧，详见 `display/memory2/report.md`。带暂停、单步和两次截图的按键测试一度出现 1.023 秒帧间隔，后台编码后两次复测的最大间隔均低于 33 ms。见 `input*/graphics.json`、`rebuild/`、`ui/` 和 `clock/`。重置局按失败保留。
- 设计测试 9/9、工具测试 44/44、接口自测、14 项基线摘要、77 组原生装配校核均通过。空目录归档恢复时重新下载并校验了依赖，`bash restore.sh --gui` 首次通过 109/109 和 113/113。同步最后的回放修复和新增测试后，原目录及恢复目录分别通过无窗口 110/110、桌面 114/114。核心 ASan/UBSan 25/25。见 `logs/check2`、`logs/check3`、`logs/restore`、`logs/ctest5-*`、`logs/retest5-clean-*` 和 `logs/san5`。
- 清理前重积分复核 85 份记录，共 1,561,104 帧，见 `verified-final.json`，两分钟驾驶另计。保留三份驾驶记录、两份运动演示和标称 M3 原生回放，遥测与光幕 CSV 经逐字节核对后无损压缩。其余已验证记录保留配置、摘要、输入与指标，逐帧复查需重新生成。清理后本轮约 489 MiB。

下一条复现命令可直接检验 V2 的迟到记录。新机器上先按[复测方法](../../AuditFollowup.md#复测方法)生成驾驶记录。下一项控制实验可分别检查冲击时的差动力矩和纵向补偿，继续把稳球与跟踪分开统计。

```bash
./build/traybot replay --verify --run run/audit2-20261221/endurance/v2
```

## 审核修复 · 2026-12-21

以提交 `51c386f` 为对照。新实验放在 `run/review-20261221/`，没有覆盖旧结果。旧程序跑 D250 12°、20 mm 连续路段，速度 1.2 m/s，球距峰值 35.84 mm，16,000 帧回放一致。传感器第 2 版改用电机时钟交付光幕，延迟、丢帧、边缘误判各用独立随机序列。初始姿态、物理参数、控制器、指令和合格线不变。

本轮结果见[审核修复与复测](../../ReviewFixes.md)。D250 配 V2.1、单轮 8 N·m 通过 **2,383 / 2,619**，常规组 567 / 567。6、7 N·m 分别通过 2,360、2,377 场。三档共 17 场结果翻转，新旧配置各复跑一次并另抽查 66 场，100 条回放与相应版本一致。完整路测用 `tools/hardware_study.py --group original`，按 8、7、6 N·m 依次跑，16 个并发，临时文件放在 `/dev/shm`。逐场数据见 `n8/`、`n7/`、`n6/` 和 `paired-exact.json`，汇总见 `reference/d250-torque-v2.json`。原始选型数据仍在 `reference/d250-torque.json`。

两项模型试验都用了 8 N·m 组的相同 708 个工况和种子。原配置通过 672 场。旋转滚球修正通过 669 场，按车重和轮径缩放负载补偿通过 673 场。后者多过 3 场陡上坡，丢了 2 条 16° 混合路线。两项均保留为实验选项，未改变默认控制律。证据见 `rolling-yaw/`、`scaled-load/` 和 `reference/d250-model-study.json`。

- 设计测试 9/9、工具测试 41/41、C++ 接口自测、14 项基线摘要和 77 组原生装配对照均通过。无窗口 CTest 101/101，桌面版 105/105。打包后在空目录使用现有依赖重建桌面版，105/105。日志在本轮目录的 `logs/check`、`logs/python-final`、`logs/ctest8-*`、`logs/clean`。未重装系统包或重新下载依赖。
- M3 低速、标称、半步长闭环均通过，标称球距 RMS 1.79 mm、峰值 5.74 mm，门槛为 30、100 mm。速度误差 0.0041 m/s，偏航误差 0.0027 rad/s，门槛均为 0.1。末秒平均绝对车速 0.0045 m/s，门槛 0.05 m/s。只保持水平和只用前馈的对照均失败，保留在 `m3/compare.json`。四种动作两种速度 8/8。M4 固定种子 0～19 通过 20/20，门槛 18/20。见 `maneuver-*/outcome.json` 和 `m4/outcome.json`。
- 8 ms 云台滞后的上坡试验没有饱和，事件与各轴限幅时长均为零。见 `lag/`。复测 39 份记录共 602,076 帧后清理了重复大文件。已精简的目录保留模型、输入、指标、事件及摘要，逐帧数据需用相同配置重建，详见 `verified.json`。
- 两轮 8° 混合路段演示均为 RTX 5080 硬件渲染，平均 60.05 FPS，最低连续一秒 59 帧，实时倍率约 1.000，满足 30 FPS 和 0.99～1.01。正常运行观测到约 +0.90 秒时钟跳变，进程内回拨 −3 秒后仍逐帧一致。见 `ui/`、`clock/`、`logs/gui-test`。屏蔽外部字体仍可导出三帧。SDL 虚拟手柄断开、重连通过。没有做实体手柄测试、跨屏缩放或 300 秒显存长测，本次只覆盖了软件输入及短时运行。

以下命令用新目录复跑本轮构建和闭环验证。完整批测命令见[复测方法](../../ReviewFixes.md#复测方法)。

```bash
set -e
mkdir -p run
z=$(mktemp -d run/recheck-XXXXXXXX)
mkdir "$z/logs"
for ver in build build-ui; do
  cmake --build "$ver" --parallel > "$z/logs/build8-$ver" 2>&1
  ctest --test-dir "$ver" --parallel 4 --output-on-failure > "$z/logs/ctest8-$ver" 2>&1
done
cmake --build build --target clock_step > "$z/logs/clock-build" 2>&1
python tools/check_hardware.py --out "$z/hardware" > "$z/logs/check" 2>&1
./build/traybot test --stage M3 --headless --controller mpc21 --compare --out "$z/m3" > "$z/logs/m3" 2>&1
./build/traybot test --stage M4 --headless --controller mpc21 --seed-range 0:19 --out "$z/m4" > "$z/logs/m4" 2>&1
for maneuver in straight turn brake slalom; do
  ./build/traybot test --stage M3 --controller mpc21 --headless --maneuver "$maneuver" --out "$z/maneuver-$maneuver" > "$z/logs/$maneuver" 2>&1
done
./build-ui/traybot demo --controller mpc21 --terrain route --grade-deg 8 --speed 1 --out "$z/ui" > "$z/logs/ui" 2>&1
LD_PRELOAD="$PWD/build/libclock_step.so" ./build-ui/traybot demo --controller mpc21 --terrain route --grade-deg 8 --speed 1 --out "$z/clock" > "$z/logs/clock" 2>&1
```

下一条复现命令为 `./build/traybot replay --verify --run run/review-20261221/ui`。下一步值得检查 16° 混合路线的两场退步，分开看过坡顶和落轮时的补偿量、滑移和球距。冲击差动和偏航模型尚未重新辨识。

## 修复前的结果 · 2026-12-20

默认底盘是 D250，轮径 250 mm，离地 100 mm，左右轮各限 8 N·m。用 `--controller mpc21` 选择 V2.1 后，原清单中 2,619 场仿真通过了 2,385 场（91.07%）。速度指令、路面、35° 倾角上限和评分方式都没变。常规组 567 场全过，算上极限和诊断工况还有 234 场没过。

下一步最值得解决的是过槽时的稳球精度。车轮扭矩从 6 提到 8 N·m，车身调整更快，托盘短时间内跟不上。单独把云台调快 25% 后，16 条标准混合路线的平均球距 RMS 从 4.55 增至 4.74 mm。当前保留原云台参数，试验中的轮端反馈也保持关闭。详见[底盘选择](../../Chassis.md)和[过槽曲线](../../Torque.md)。

复现原车用 `--hardware base`。复现 D250 的另外两档用 `--wheel-nm 6` 或 `--wheel-nm 7`。下文按时间保留各阶段用过的命令和当时的结论。早期记录里的“默认”指当时的配置。原车发布版为 `v2.0.0`，报告和回放的恢复办法见[换机与存储](../../Restore.md)。

工程根目录为 TrayBot-C。2026-12-19 首次实施，Ubuntu 24.04 WSL2，GCC 13.3，CMake 3.28，Ninja，24 个逻辑核。原始解压目录无 Git 元数据。保留 results/，原始文件摘要见 run/setup/baseline.sha256。
