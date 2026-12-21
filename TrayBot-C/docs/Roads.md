# 托盘稳球与双轮越障

新算法对照用 [D250 的 352 场分组测试](Course.md)。本页用 V1、V2 的原车复现历史路测。`tools/roads.py` 自动选择原车。单独运行下面的示例时，去掉 `--hardware base` 就能在同一条路上试[当前默认的 D250](Torque.md)。

先按 [README](../README.md) 构建。下面的命令从 `TrayBot-C/` 执行，省略 `--out` 时程序新建实验目录。`road` 是全释放无窗口工况，`demo` 和 `bench` 接受同一套路面参数。`drive` 的驾驶指令来自操作者，地图有明确边界。

## 最短复现

~~~bash
./build/traybot road --hardware base --controller classical --terrain step --side left --relief-mm 10
./build/traybot road --hardware base --controller mpc --terrain groove --length-m .10 --relief-mm 10 --sharp
./build/traybot road --hardware base --controller mpc --terrain pit --side right --relief-mm 20 --mesh-y-mm 25
./build/traybot road --hardware base --controller mpc --terrain wave --length-m 2 --relief-mm 30 --cycles 2
./build/traybot road --hardware base --controller classical --terrain uphill --grade-deg 12 --length-m 2.6 --maneuver turn
./build/traybot road --hardware base --controller mpc --terrain downhill --grade-deg 8 --length-m 2.4 --road-start-m 7.4 --maneuver brake --yaw-radps 0
./build/traybot road --hardware base --controller mpc --terrain flat --target-mps 3 --maneuver slalom --yaw-radps -.6
./build-ui/traybot demo --hardware base --controller mpc --terrain route --grade-deg 8 --relief-mm 10 --speed 1
~~~

默认 H = 830 mm，固定立柱质量，车速 1.2 m/s。车辆在原点静止起步，沿 +X 行驶。地形相对世界固定。`--target-mps` 范围 0.2～3 m/s，超过 1.2 m/s 采用压力加速度上限 2 m/s²。`--speed` 调墙钟倍率。`--side left` 对应 +Y，`right` 对应 −Y，`both` 为两条轮迹。`--yaw-radps` 的正方向为左转，范围 ±0.6 rad/s。路测默认直行，显式 `--maneuver brake` 如需无转弯请同时加 `--yaw-radps 0`。

## 实体路面

路面生成见 [road.cpp](../src/road.cpp)，编译成和车轮真实接触的 MJCF。高度场用归一化标高、自有基准高程及实际长度和宽度。所有高度直接嵌入 model.xml。详见 [MuJoCo 高度场说明](https://mujoco.readthedocs.io/en/stable/XMLreference.html#asset-hfield)。用射线核对标高、单侧轮迹和单元格的三角剖分。默认 GPU 视图读取编译后的网格和几何体，右侧显示的球位真值仅用于展示。原始 `test --stage M3` 使用无限平面，`road --terrain flat` 使用平坦的有限高度场。两者的接触离散和转向阻力有差别。

| 参数 | 几何和默认值 |
|---|---|
| `--road-start-m` | 默认在 X = 2 × 目标车速处开始，单位 m。比较时位置不随实测车速移动 |
| `uphill`、`downhill` | `--grade-deg` 为恒坡段角度的正值，默认 4°。路长 3.6 m，首尾各 0.60 m 用半余弦过渡坡度，短路段过渡长度最多占全长的 1/4。离开坡道后是水平面 |
| `wave` | `--length-m` 是波长，默认 2 m。`--cycles` 默认 2。`--relief-mm` 为单边幅值，默认 10 mm，首尾各四分之一波长渐入渐出 |
| `step` | 高 10 mm、长 240 mm 的有限凸台，有上、下两个边缘 |
| `groove` | 深 10 mm、沿行进方向宽 100 mm 的横槽，可改变槽宽和深度 |
| `pit` | 椭圆余弦凹坑，纵向直径 240 mm、横向直径 320 mm，中心在指定轮迹。双轮模式为左右各一个凹坑 |
| `rough` | 默认 6 m 内依次经过凸台、横槽、左坑、右坑、两周期起伏。两坑纵向直径均为 280 mm。各段使用同一幅值 |
| `route` | 在 `rough` 上叠加前半段上坡和后半段下坡，坡顶切线水平。最终回到起始高度。全程无复位 |
| `--sharp` | 适用于 `step`、`groove`。用三段底部齐平的实体箱体形成竖直面。单轮工况在指定轮中心左右各 135 mm 内生效，其余两个侧带连续平整。每块地面均与两轮显式配对并参与车体触地检测 |

常规凸台和槽边沿行进方向有 10 mm 过渡。横向局部凸台和槽在中心两侧各 110 mm 内为全幅，再各过渡 50 mm。高度场纵向网格默认平滑路面 40 mm、局部冲击路面 10 mm，横向对称路面 500 mm、局部路面 50 mm。`--mesh-mm` 和 `--mesh-y-mm` 可细化。网格节点、轮径、轮宽及接触刚度都会影响实际激励，窄槽可能被轮胎跨过。几何深度与轮心下落量分开看。直角箱体没有网格，不能同时指定网格间距。

## 控制与测量边界

两版使用同一测量、执行和评分程序。`--stabilization standard` 保留路面扩展前的控制逻辑，`adaptive` 对应第一轮抗冲击实验，`recovery` 增加了冲击后的航向与稳球恢复。地形种类、轮端接触力、地面真高、球心真值、未来指令和扰动计划都不进入估计器或策略。编码器、两组 IMU 和按几何遮挡生成的光幕是在线测量。实验中给出的轮载、滑移、悬空及碰撞数据属于离线评分和显示。

1. 车身速度由轮速加俯仰角速度折算，正常时用加速度计和编码器的速度增量校正俯仰。大残差、明显竖向冲击或左右轮速差与偏航不符时，用陀螺积分和绕轮轴的角动量方程短时传播，轮速重新可信后再融合。
2. 使用 `s = x + Lθ`，将车身动力学合成 `C·s̈ = ml·g·sinθ − T`。由速度差分估计持续负载 T。左右轮速残差超过 0.15 m/s 后短时拒绝污染样本。载荷估计在失载后比横向抑振更早恢复。支点运动残差低通 55 ms，配合俯仰角速度抵消支架运动。
3. 横倾由车身陀螺与低频重力参考估计。横向支点速度按光幕速度估计的带宽滤波。球的目标始终是托盘几何中心。差速反馈在持续偏航偏差和单轮受冲击时加强。观察到上坡阻力并失载时，保留抗负载的同向请求，避免轮胎再次接地时车身继续前翻。
4. 高于标称速度且偏航跟踪误差小于 0.15 rad/s 时，若车身向外横滚、角速度超过 0.1 rad/s、横滚角小于 0.08 rad 且垂直比力介于 5 和 9 m/s²，视为可能有一轮下落。用轮速差扣除偏航后的残差估计该轮滑移，沿行驶方向最多增加 3 N·m 请求，避免悬空轮在遇到下一处边沿前失速。另一轮不加此项。补偿记录在 descent_L_Nm、descent_R_Nm，属于限幅前请求。
5. 所有请求均走公共限幅器，实际可用力矩由执行拍的转速和符号决定，这批原车试验的四轴连续上限均为 4 N·m。默认 D250 把轮端上限提高到每轮 8 N·m，云台不变。请求值可以大于限值，实际施加值须单列检查。0.5 ms 步长在每个 1 ms 电机周期中途保持原值，瞬时转速继续变化。无短时峰值、隐藏支撑、姿态复位或闭环外力扶正。V2 仅替换 100 Hz 外环，预测、松弛和回退见 [MPC](MPC.md)。

### 单轮冲击后如何恢复

逐帧回看 2.2 m/s 左轮过 10 mm 凸台的失败局时，发现球已回到中心附近，车辆仍沿偏转后的方向行驶，最终从路面侧边滑落。只控制偏航角速度会留下航向误差。恢复控制在原有抗冲击控制上做了以下改动。

- 检测到横滚扰动时，短时间积分陀螺推算的航向角速度与指令之差。偏差超过 0.105 rad 后，给恢复留出 6 s。等横滚角、角速度分别回到 0.012 rad、0.08 rad/s 以内并稳定 80 ms，再平滑加入航向反馈。纠偏目标不超过 0.6 rad/s。偏差超过 0.5 rad 时先通过原指令整形器减速。控制器没有横向位置测量，恢复航向后仍可能偏离原轮迹。
- 估计车速超过 1.6 m/s、车体继续向外横滚且陀螺横滚读数超过 0.3 rad/s、偏航速率误差超过 0.5 rad/s 时，启动 300 ms 的托盘横滚补偿。后续同类冲击可续期。使用已有 IMU 和关节轨迹修正托盘法向及滚转速率，仍由公共限幅器按实测转速裁剪力矩。
- 横滚补偿期间，估速高于 1.85 m/s 时允许差动力矩请求的分配上限随速度增加，每增加 1 m/s 增加 4 N·m，最多增加 1.6 N·m。实际电机仍按连续包络限幅。记录这段时间内估计横滚角的绝对值峰值。冲击与随后的俯仰回摆会先后推走小球，峰值从 0.05 到 0.10 rad 时，把已有的支点加速度估计乘以 0 到 0.8 的线性渐增系数，加入纵向托盘前馈。该增量最多 1.04 m/s²，横滚补偿结束后再保持 700 ms，期间沿用峰值并实时更新支点加速度。
- 短暂保护结束时，按离散控制拍求出剩余制动量。这样速度回到目标且加速度为零时，自动轨迹能重新接管，避免正常停车指令再被保护整形器延迟。评分始终使用原始任务指令。

### 标称车速下的负载响应

将车轮进入和离开障碍的时间单独截出后，发现连续上下坡的偏心主要沿前后方向。恢复控制在检测到持续负载后的 450 ms 内，向俯仰伺服增加 60% 的已整形关节参考角速度，同时将滤波支点加速度的直接前馈系数从 0.20 降到 0.10。V1 和 V2 回退时用的球位反馈，在上述时段或轮速差异常后的 600 ms 内，将固有频率从 2 提到 2.5 rad/s，阻尼比保持 0.85。车速指令绝对值从 1.2 增至 1.6 m/s 时，以上增量线性降到零。

附加重物时，直接提高反馈会让部分工况出现振荡和碰框。若车辆正按指令加速，纵向参考加速度绝对值超过 0.35 m/s²，同时测得反向的等效阻力矩超过 0.35 N·m，控制器就停用这组额外增益直至复位。下坡或冲击也可能产生类似信号。它只提示动力学与标称响应不一致，不能用来识别真实载荷。坡度、附加质量与接触力始终不输入控制器。

`events.csv` 中 `recovery_mask` 在状态变化时输出，1 表示航向恢复，2 表示保护减速，4 表示托盘快速横滚补偿，8 表示俯仰回摆补偿，16 表示标称速度下的俯仰负载响应。多项同时生效时取按位或。回放按原记录的控制策略重建。

## 成对测试计划

~~~bash
python3 tools/roads.py --bin ./build/traybot --suite smoke --jobs 6 --out run/small-road
python3 tools/road_report.py run/small-road
~~~

完整复现实验前准备约 190 GiB 可用空间，或只选所需组。`tools/roads.py` 在首局开始前写出 plan.json。每局由独立 C++ 进程执行，按原始计划汇总到 summary.csv。原控制对照包含预期失败，先单独运行并检查日志，退出码 1 表示存在未通过的非极限工况，退出码 2 表示记录或执行异常。下列目录需使用新路径。

~~~bash
python3 tools/roads.py --suite nominal combined maneuvers routes --stabilization standard --out run/before --jobs 8
python3 tools/roads.py --suite nominal combined geometry disturbed resolution routes maneuvers impulses uncertainty limits sharp approach holdout --stabilization adaptive --out run/after --jobs 8
python3 tools/road_report.py run/after --baseline run/before
python3 tools/road_repeat.py run/after --out run/after-verified --jobs 8 --ram
~~~

| 测试组 | 两版合计 | 用途 |
|---|---:|---|
| nominal | 120 | 0.6、1.2 m/s，双向坡道、波浪、双轮及左右单轮凸台、槽、坑和连续颠簸 |
| combined | 58 | 爬坡转弯、下坡转弯、制动、换向与加大颠簸 |
| geometry | 96 | 630、780、1030 mm，各两种立柱。另有平地五档全测试 |
| disturbed | 320 | 每版 8 类路面 × 20 组初态、时延、抖动、丢束及边缘误差 |
| resolution | 140 | 0.5 ms、纵横向细网格、碰撞位置先后偏移、细网格与半步叠加 |
| routes | 128 | 不间断上坡下坡与交错障碍，4 种速度 × 4 档坡度 × 4 档幅值 |
| maneuvers | 60 | 每 0.3 m/s 递增至 3 m/s，分别急停和左右换向 |
| impulses | 104 | 正负 X、Y 方向 0.25～10 N·s 开环冲击和半步对照 |
| uncertainty | 180 | 未知附加质量、轮地和球盘摩擦变化 |
| limits | 1144 | 0.6、1.2、2、3 m/s 离散极限，不在首次失败后提前截断扫描 |
| sharp | 552 | 直角凸台和槽壁、左右轮、障碍位置与半步长 |
| approach | 1200 | 第一轮参数冻结后运行，1.2～3 m/s 每 0.2 m/s 逐挡复验单轮越障 |
| holdout | 400 | 第一轮参数冻结后运行，独立种子 1100～1119，每个种子 10 种路面和运动 |
| phase（附加） | 448 | 左轮撞 10 mm 台，8 种车速、两种边缘、7 个起点、两组初态与传感条件 |
| transfer（单独复验） | 288 | 新尺寸、速度和种子，72 组 × 两步长 × 两版，原控制和恢复控制各运行一批 |

`approach` 比较单侧 10 mm 凸台、宽 220 mm 深 10 mm 的槽、长 240 mm 深 20 mm 的凹坑。台和槽各用高度场、直角箱体两种实体模型。每版每档每种几何测左右轮、两种步长、三种入射条件，共 12 局。三种条件为默认初态与位置、提前 90 mm 配种子 2201、推后 130 mm 配种子 2202。后两种同时用初态扰动、丢帧、抖动和边缘误差。与 `limits` 一样，低速失败后继续测更高速度。

`--perturb --seed N` 复用 M4 的初始俯仰 ±1°、初始球距 0～30 mm 和 5～15 ms 光幕延迟。`disturbed` 与 `holdout` 还加入 5% 帧丢失、3 ms 抖动和 5% 边缘误差选项。调试种子 0～19。`--payload-kg` 只改变盘体原包络内均布的质量，实际模型重算质心与惯量。`--wheel-mu`、`--ball-mu` 只改变物理接触对。控制器继续使用名义参数。`--push-x-ns`、`--push-y-ns` 是专用扰动实验，在 5.000～5.050 s 对车架云台支点施加世界坐标系中预先指定的水平力。该力独立于车身响应，记录在 push_X_N 和 push_Y_N，默认两列全零。

附加位置对照单独运行。与正式速度扫描重叠的 48 局用于交叉核对。分析工具复算原始力模、10 ms 平均力的峰值、超出 2 N 的持续时间与积分、每侧轮载以及进入凸台前后的速度误差。起点提前或推后会改变固定评分窗口内的冲击占比。

~~~bash
python3 tools/roads.py --suite phase --stabilization adaptive --out run/arrival --jobs 8
python3 tools/road_report.py run/arrival
python3 tools/road_repeat.py run/arrival --out run/arrival-verified --jobs 8 --ram
python3 tools/road_impact.py run/after --phase run/arrival --out run/contact-review
~~~

### 原控制与恢复控制的逐局对照

前两批已用于排查问题和设计恢复控制。另预先固定 `transfer` 的几何与种子 3600～3671。新批次含 8、12 mm 凸台和凹槽，16、24 mm 凹坑，以及 6°、14° 的复合路线，速度为 1.2、1.5、1.75、2.05、2.3、2.7 m/s。每个种子分别以 1 和 0.5 ms 积分，控制、传感和通信时刻不变。两版从相同初态接受相同任务。通过数使用各自完整试验，比较球距时只取两次仿真共有的时间段。

下面的命令接续上方 `run/after` 和 `run/arrival`。一次只跑一对也可以。各批原始记录和重复积分需要额外空间。

~~~bash
python3 tools/roads.py --suite nominal combined geometry disturbed resolution routes maneuvers impulses uncertainty limits sharp approach holdout --stabilization recovery --out run/new-road --jobs 8
python3 tools/roads.py --suite phase --stabilization recovery --out run/new-phase --jobs 8
python3 tools/roads.py --suite transfer --stabilization adaptive --out run/transfer-old --jobs 8
python3 tools/roads.py --suite transfer --stabilization recovery --out run/transfer-new --jobs 8
for batch in new-road new-phase transfer-old transfer-new; do
    python tools/road_report.py "run/$batch"
    python3 tools/road_repeat.py "run/$batch" --out "run/$batch-verified" --jobs 8 --ram
done
python3 tools/recovery_report.py --pair run/after run/new-road --pair run/arrival run/new-phase --pair run/transfer-old run/transfer-new --out run/recovery-review
python3 tools/road_impact.py run/new-road --phase run/new-phase --out run/new-contact
python3 tools/road_video.py run/after --recovery run/new-road --out run/recovery-review/media
~~~

### 复验与磁盘用量

只想复现已有工况时，先按[批量复验](Restore.md#批量复验)用 `tools/reproduce.py`。`run` 恢复单局完整轨迹，`verify` 可顺序核对 10,476 局并逐局回收临时轨迹。下面的流程用于已有完整原始记录的批次。

`tools/road_repeat.py` 逐局调用原生 `replay --verify`，比对模型、输入、回放、遥测、事件、光幕、指标和 MPC 的逐周期记录。仅忽略求解用时和线程周转用时两列。即使原局失败，重测应在同一物理步复现失败。用 `--ram` 时，临时重复轨迹写入 `/dev/shm`，保留摘要、日志和所有差异。省略该选项时在输出目录比对。`--keep` 另外保留完整复验轨迹，与 `--ram` 互斥。

中断后使用原命令加 `--resume`，要求程序、计划、摘要和校验工具一致。续做只认已写完整且与原生记录相符的回执，保留未完成的尝试。检查 `summary.json` 的 `identical` 与 `trials` 一致，逐局对照见 `matches.csv`。

记录工具的独立回归命令为 `PYTHONPATH=tools python3 tests/records.py -v`。它覆盖压缩往返、硬链接、损坏记录、禁止覆盖、MPC 比较规则及续做回执。在分析环境运行 `PYTHONPATH=tools python tests/reports.py -v` 检查过障段时间边界和损坏指标。实际实验要另外运行上面的原生批测与重新积分。

另用 `PYTHONPATH=tools python tests/driving.py -v` 校验正向和反向过障、指令变化、稳态取样与回放摘要。窗口驾驶脚本和复现命令见 [README](../README.md)。这组使用原生 drive 记录的实际指令，停车及运动时间与 16 s 正式轨迹不同。剧烈变向时分别列出全程误差和稳态误差。每次坡中停车以再次起步前一秒为准，车辆两轮都须位于恒坡区间。连续路线去程和返程各自核对双轮进出与指定坑位，保留原有 100 mm 轮迹对准要求。

实验结束后可运行 `python3 tools/traces.py run/arrival` 预览，再加 `--compress`。只压缩 `telemetry.csv` 和 `ir.csv`，每个文件都解压并逐字节核对。原生回放与命令行复验无需解包。绘图、预测、辨识和冲击分析会自动读取 `.csv.gz`。单独导出可用 `gzip -dc 路径/telemetry.csv.gz > run/新文件.csv`。本机早期调参目录若含 `records.tar.zst`，可用 `tar --zstd -tf` 列出文件，提取时选新目录。当前版本证据位于 `run/terrain/delivery` 和 `run/terrain/delivery-phase`。原控制保留在 `run/terrain/release` 和 `run/terrain/phase`。

## 如何判定

原 M3 全部门槛不变。另要求两轮在地图内越过整个特征段，进入按任一轮中心到首端一个半径算，驶离按两轮都越过末端一个半径算。局部坑和单轮障碍要求相应轮心轨迹到目标中心平面距离不超过 100 mm。连续路面需左右坑都命中。绕开障碍、没走完和滑出地图均失败。首个物理终止的原因为碰框、落球、车体触地、倾斜超过 35°、重置或接管等。触地部件在 ground_contact 中。first_violation_s 记录峰值超限或某评分窗口即使剩余误差全为零也已无法通过的首个时刻。单项误差超限后继续积分到终止，保留恢复过程。

回放的球距、速度与力矩按物理步计算。局部窗口延伸到驶离后 0.5 s。轮胎接触法向力小于 1 N 记为失载，球底距盘面大于 1 mm 记为离盘。回中时间从驶离到首次在 15 mm 内持续 0.5 s 的起点。急停距离从 11 s 沿轮轴水平轨迹累计至首次连续 0.5 s 绝对速度不超过 0.05 m/s 的起点。离线浏览器按 40 ms 汇总曲线，判定始终使用原始时间步。

极限扫描允许失败，全部结果保存在报告内。车身或关节加速度、球盘接触力超出选型包络时，即使指标达标，也应按实测冲击单独核算机械强度、驱动与结构余量。当前模型未校准真实轮胎变形、路面磨损、传动间隙或实体传感器偏置，不能据此给出实车通行保证。

## 回放和视频

按数字 6 切换轮地接触特写。单侧障碍跟踪对应车轮，双轮路面默认看右轮。数字 4 为 +X 朝上、+Y 朝左的托盘俯视。图上的小圆半径 30 mm。球位小图可以按 Z 切换范围。角标的离线导出频率表示每个仿真秒取样几次，窗口实时率另测。

~~~bash
src=run/terrain/delivery/sharp/v2/step-10-left-v2
./build-ui/traybot replay --run "$src" --camera 6 --speed 0.25
./build-ui/traybot replay --run "$src" --out run/clip --frames run/clip/frames --camera 6 --fps 240 --from-s 5.2 --until-s 5.95
python3 tools/road_video.py run/terrain/delivery --out run/video --gui ./build-ui/traybot
~~~

`--from-s` 和 `--until-s` 限定离线导出时段，默认整局。`frame_times.csv` 保存导出帧号、目标时刻和实际采用的记录时刻。FFmpeg 按 30 帧/秒播放每仿真秒的 240 个样本即为 1/8 倍，未插值生成姿态。成对视频需要带 libass、libx264 的 FFmpeg、ffprobe、Noto Sans CJK SC 字体、NumPy 与可用的 GPU 显示。命令可追加 `--shots step center edge` 只合成所选片段。主画面、轮子与俯视图都由 C++ 按记录的全关节位置和速度重建。指标取自各局 metrics.json，球距曲线按水平像素分桶保留最大值。冻结的末帧带有提示，失败局曲线在终止点截断。源回放哈希与输出视频信息在视频目录内的 receipt.json。导出程序逐段做完整解码检查。

