# V7.6 Pure 2-Joint 单阶段托盘实验

**第 4,900 批没有达标，保留原版 2a 作动态对照。** 这次能把车停得更安静，主车驻车俯仰从 0.401° 降到 0.137°。代价出现在高速起步，七条新丢的道路有六条在约 4 秒就出现球距峰值。平地 69 场都跑满了，18 场同时超过球距 RMS 和峰值上限。停止训练，保留末批结果，不挑中间权重。

[2a 与道路续训](../../V76-Free.md)的制动球偏越来越大。[2a-R](V76-Tray-R.md)的驻车通过数从 5 升至 15，但道路精度下降。这里只再做一轮混合课程，检验同一个托盘网络能否兼顾这两类任务。所有数据来自 D250 仿真。

## 双步长成绩

按 1 ms / 0.5 ms 排列，结果相同时只写一次。两档均按原规则，部署关探索。V2.1 只列已有的同场对照。球距取事先固定的 30 条道路，逐场计算 RMS 再取平均，包含本次未通过的场次。

| 方案 | 平地 /69 | 站立抗扰 /24 | 驻车 /18 | 道路 /48 | 完赛 /48 | 固定 30 场球距，mm |
|---|---:|---:|---:|---:|---:|---:|
| V2.1 MPC | 69 | — | — | 36 | 41 | 3.38 / 3.39 |
| 2a | 69 | 24 | 5 | 31 | 41 | 9.20 / 9.18 |
| 2a-R | 69 | 24 | 15 | 30 | 40 / 41 | 13.24 / 13.25 |
| 2b | 69 | 24 | 4 | 31 | 41 | 10.85 / 10.83 |
| 2-Joint | 51 | 24 | 15 | 25 / 24 | 41 | 23.52 / 23.50 |

![同场开发道路和纵推跟速误差](../../../reference/rl-v76/pure/mixed-results/common.png)

[逐场对照](../../../reference/rl-v76/pure/tray-mixed/vs-2a.tsv)显示，M3 为 22/30，急停 9/13，双向 S 弯 20/26。3 m/s 的十种构型中只有两种达标。标准档 20/20、再起步 6/6、双向受推回位 2/2。运动档四次均完赛，全部失分。飞智指令回放两档都跑满 127.92 秒，平地通过，驾驶场球距超限。四次道路纵推仍为 0/4。未做实体手柄实驾。

相对 2a，[两档同丢七场](../../../reference/rl-v76/pure/mixed-results/roads.tsv)，包括沟槽 005、029、041，起伏 008，平地 022、024、046。只有沟槽 005 的峰值出现在 6 秒后。主步长救回了混合路 035，速度 MAE 为 0.09715 m/s，半步长为 0.10117 m/s，仍按失分计。固定 30 场两档球距 RMS 逐场升高。1 ms 的速度 MAE 由 0.01858 略降到 0.01788 m/s。

## 起步与驻车的差别

[固定 30 场分段回放](../../../reference/rl-v76/pure/mixed-results/windows.tsv)采用共同时间窗内全部样点合并计算。1 ms 起步段（2～4.5 秒）的球距 RMS 从 11.29 升到 46.51 mm，制动段（11～15 秒）从 11.78 升到 28.34 mm。两段均未出现云台力矩饱和。起步前则从 4.57 降到 3.22 mm。

取 [3 m/s 急停](../../../reference/rl-v76/pure/mixed-results/phases.tsv)这一局，2-Joint 全程峰值 128.53 mm 出现在 4.088 秒，纵向球偏 −128.53 mm。制动峰值为 126.17 mm。把[同一份 2a 感知历史和轮端动作](../../../reference/rl-v76/pure/mixed-results/start-plane.tsv)送给两套托盘策略，3～3.6 秒平均世界系俯仰目标从 10.01° 降到 7.98°，3.6～4.1 秒从 9.43° 降到 7.27°。这说明托盘策略本身给出的前倾角更小。改变课程和探索的影响在本轮无法单独分离。

18 种车净位移都小于 10 mm，最大 2.91 / 3.04 mm。630、680 mm 固定质量和 780 mm 线密度模式的俯仰标准差仍超过 0.20°。主车末 24 秒俯仰为 0.137° / 0.137°，横滚为 0.291° / 0.293°。[分段记录](../../../reference/rl-v76/pure/tray-mixed/idle.tsv)显示，前 32 秒几乎没有横滚，64 秒后仍有约 0.71 Hz 的慢摆。横滚单列观察，不改变驻车判据。

## 训练覆盖与稳定性

[训练记录](../../../reference/rl-v76/pure/tray-mixed/)共 4,900 批，48 路 × 128 拍，每拍 20 ms。训练进程在 RTX 5080 和 24 个逻辑核上运行 2,097.96 秒，其中采样 1,661.79 秒，更新 296.64 秒，其余含监测与归档。初始托盘权重与 2a 逐字节一致，底盘始终冻结且每拍轮端噪声为零。

- [实际覆盖](../../../reference/rl-v76/pure/tray-mixed/coverage.tsv)中，连续驻车超过 32 秒的后续样本有 2,136,526 拍，占 7.10%。全训练驻车锁存占 32.51%。[高速制动](../../../reference/rl-v76/pure/tray-mixed/brake.tsv)覆盖十种构型，正向指令至少 2.95 m/s、制动前实速达到 2.5 m/s 且跑完全程的有 840 局。完赛不保证球距达标。
- 3,628 批触发减半，未整步拒绝，接受 33,214 次更新。原 2a 和 2b 合计为 53,092 次。同样的采样预算没有带来相同的更新量。起始概率比最大误差 0.0000968，接受 KL 最大值 0.00999984。
- [中途监测](../../../reference/rl-v76/pure/tray-mixed/monitor.tsv)只检查高速 M3、3 m/s 急停和长驻车。第 3,000 和 3,500 批高速均为 10/10，驻车分别为 14/18 和 16/18。第 4,000 和 4,500 批驻车均为 18/18，高速分别降到 8/10 和 4/10，末批只剩 2/10。按约定只使用末批 EMA。末批原始权重虽有驻车 18/18，平地仅 47/69、道路 23 / 22 场，不替代 EMA。

长驻车样本占比达到预定范围，高速制动也覆盖了全部十种构型。即使不加轮端噪声，仍有明显的动态稳球退步。这组单种子试验不能证明 PPO 的理论上限，也不能证明上轮所有退步都由轮端噪声造成。未开启新种子、公开 352 场或新盲测。

## 训练前固定的条件

- 从 [联合课程底盘](../../../reference/rl-v76/pure/joint/)第 9,750 批 EMA 出发，底盘全程冻结，轮端探索严格为零。保留原 50 Hz 决策、500 Hz 伺服、1 kHz 执行器、自由球耦合和驾驶输入处理。托盘只用已到达的传感数据、估计、指令、设计参数和本拍轮速增量。
- 复用 2a 初始化种子 1662000000 和流 0，重新随机初始化托盘，核对初始权重与 2a 一致。新课程单独用 1700000000 起的场景种子。流 9 只用于 51 批短测。保持原 PPO、奖励、学习率起止值和 EMA 系数。第 4,900 批 EMA 是唯一判定对象，共 30,105,600 个决策步，与 2a 加 2b 预算相同。
- 每 50 批换场。每五组 240 路中，驻车与再起步 48、平地脚本 60、连续驾驶 36、局部障碍 36、坡道与其他道路 36、推力及驾驶场 24。第一批就有全部六类任务，前 1,200 批逐步增加难度。记录十种构型真正达到高速并完成制动的次数。连续驻车超过 32 秒的后续样本目标为总拍数的 6%～8%。
- 托盘标准差可学习，上界由 0.04 逐步降到 0.015。仅在上一拍已经锁存、本拍零指令且运动很小时收缩至 0.5 倍，收缩下界 0.006，且不超过正常探索。受推或驾驶时恢复。按动作前状态保存倍率与实际标准差，新旧似然使用同一倍率。任一批初始概率比误差须小于 0.0002，分组接受 KL 不超过 0.01。
- 先用独立流核对第 51 批、复位和换场。正式训练复查第 51、250、500 批，此后每 500 批和末批记录更新数、回退、驻车锁存和制动，期间不按成绩选模或改配方。

## 判定与停止条件

按 1 ms 和 0.5 ms 分别核对平地 69/69、站立抗扰 24/24、标准档 20/20、18 种构型 128 秒驻车全部净位移小于 10 mm 且末 24 秒俯仰标准差小于 0.20°。保留再起步、双向受推、运动档和飞智回放。开发道路目标至少 31/48，固定 30 场球距 RMS 均值不超过 10 mm，另列完赛数与得失。保持全部原始成绩和门槛。比较 2a、2a-R、2b 和 V2.1。单种子跑完即停止，不追加联合微调或更改默认控制器。

## 启动检查

原版 2a 归档的 772 行双步长评分复现一致。独立流 9 的 51 批短测中，平均每批接受 11.71 次更新，11 批减半，未整步拒绝，起始概率比最大误差 0.00000191，接受 KL 最高 0.00999963。全批锁存占比 37.60%。短测仅验证接口，不能预判后期收敛。

每 48 路固定留出 4 条 128 秒和 1 条 64 秒的驻车任务。64 秒任务在同一组内可完成两局，因此配置的 32 秒以后拍数上限占 7.29%，实际有效覆盖要扣除提前失败等影响。十种构型轮换到四种高速脚本。原始轴值和已映射指令沿用各自输入通道。探索倍率、下界只用于训练采样和对数似然，默认值仍可复现 2a-R。

~~~bash
export PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export CUBLAS_WORKSPACE_CONFIG=:4096:8
d=$(mktemp -d run/v76-tray-joint-XXXXXXXX)
p=reference/rl-v76/pure
cmake --build build-rl --parallel > "$d/build-rl.log" 2>&1
python rl/v76free_eval.py "$d/base" --source "$p/tray-flat" > "$d/base.log" 2>&1
gzip -cd "$p/tray-flat/scores.tsv.gz" | awk -F '\t' '$1!="level"' | cmp - "$d/base/scores.tsv"
python -m unittest -v rl/test_v76joint.py rl/test_v76pure*.py rl/test_v76tray*.py rl/test_v76free.py > "$d/tests.log" 2>&1
python -u rl/v76pure_train.py "$d/smoke" --smoke --tray-from "$p/joint/ema.npy" --tray-joint > "$d/smoke.log" 2>&1
python -u rl/v76pure_train.py "$d/mixed" --tray-from "$p/joint/ema.npy" --tray-joint > "$d/mixed.log" 2>&1
~~~

## 复测与归档

在 TrayBot-C 目录使用 traybot 环境。只复测时，设置上文环境变量并创建新的输出目录，直接读取已归档的末批。脚本会核对冻结底盘哈希。早期终止与分项缺测保留在原始表中。

~~~bash
(cd "$p/tray-mixed" && sha256sum --quiet -c SHA256SUMS)
python rl/v76free_eval.py "$d/mixed-replay" --source "$p/tray-mixed" > "$d/mixed-replay.log" 2>&1
cmp <(gzip -cd "$p/tray-mixed/scores.tsv.gz") "$d/mixed-replay/scores.tsv"
models=(2a=$p/tray-flat 2a-R=$p/tray-flat-r 2b=$p/tray-road 2-Joint=$p/tray-mixed)
python rl/v76free_compare.py "$p/free-mpc.tsv" "$d/compare" "${models[@]}" > "$d/compare.log" 2>&1
python rl/v76free_windows.py "$d/windows.tsv" "${models[@]}" > "$d/windows.log" 2>&1
python rl/v76free_diagnose.py "$d/same-input" "${models[@]}" > "$d/same-input.log" 2>&1
~~~

重新训练后，按下列步骤独立生成归档，保留旧参考。V7.5-F 的共同存活、完赛和通过窗口在 `matched-F.tsv.gz` 中。原始和 EMA 两套策略合计 772 行，已独立复测一致。

~~~bash
src="$d/mixed/batch-4900"
python rl/v76free_eval.py "$d/mixed-final" --source "$src" > "$d/mixed-final.log" 2>&1
python rl/v76tray_pairs.py "$d/F" > "$d/F.log" 2>&1
python rl/v76tray_pairs.py "$d/F" --source "$src" --scores "$d/mixed-final/scores.tsv" --out "$d/mixed-F" > "$d/mixed-F.log" 2>&1
python rl/v76free_report.py "$d" mixed "$d/archive" > "$d/report.log" 2>&1
~~~
