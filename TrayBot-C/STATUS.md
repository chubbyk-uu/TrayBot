# TrayBot 当前进度

**2026 年 12 月 27 日，V8-2R2 已停止，两条微调分支均未采用。** 8050 和 6700 分支在第 100 和 150 批出现 12° 上坡停车振荡，保留原 SAC 开发基线。没有更改评分和默认控制器，没有重训 PPO、训练新托盘、启动 V8-3～5 或读取公开及盲测清单。

[停车微调](docs/V8-Stop.md) · [本轮证据](reference/rl-v82r2/README.md) · [修正版复核](docs/V8-2R.md) · [原版报告](docs/V8-Chassis.md) · [训练权重与逐场数据](reference/rl-v8/README.md) · [V8 方案](docs/V8-Plan.md) · [最近一次完整验收 V7.6](docs/V76-Accept.md) · [文档目录](docs/README.md) · [历次交接](docs/archive/status/README.md)

## 12 月 27 日　R2-3 双步长复核与归档

D250，固定球 SAC 同一原始种子 2014000000。两分支各取第 50 批和触发早停的末批，共四份。固定球四种平地各 69/69、驻车 18/18、3 m/s 速度误差均低于 0.020 m/s，但 12° 上坡位移 P90 由 733 / 734 增至 1019 / 1020 mm，备选由 962 / 961 增至 2439 / 2447 mm。两分支末批分别出现 1 / 0、5 / 6 场 25 Hz 告警。8050 + 50 仅水平盘道路多过一场，接原 V7.6 托盘仍为 32 / 31，长驻车 13 / 13。详见[报告](docs/V8-Stop.md)。当前不再追加训练。

现场 `Z=run/v82r2-1q6zZ6wE`。各权重依次执行 `rl/v8_eval.py eval`、`rl/v8_stop_check.py`、`rl/v8r_parking.py`，命令见[数据说明](reference/rl-v82r2/README.md)。执行 `python rl/v8_stop_effect.py "$Z"`，从 `run/v82-margin-n7ABbtfs/stops.tsv` 复制原始 400 场到 `$Z/parents.tsv`，再执行 `python rl/v8_stop_report.py "$Z" reference/rl-v82r2`。重复归档逐字节一致。用归档的 8050 + 100 权重重跑双步长坡停和邻近坡度共 240 场，结果逐字节相同，见 `$Z/replay-F63MzjJc`。90 项相关测试通过，日志 `$Z/verified.log`，未运行涉及公开或盲测清单的测试。复核先用 `(cd reference/rl-v82r2 && sha256sum --quiet -c SHA256SUMS)`，再按数据说明复现主分支振荡。

## 12 月 27 日　R2-2 备选分支也触发早停

D250 固定球，第 6700 批 EMA，微调随机流 2014670000。复用主分支流程，把输出换为 `$Z/backup`，预热采样和配对采样各加 `--start 6700`，执行 `python rl/v8_stop_tune.py "$Z/backup" --limit 500`。第 50、100、150 批的 12° 上坡锁存分别为 9、3、8 场，位移 P90 从原来的 962 mm 增至 2439 mm。第 150 批有 5 场 25 Hz 告警。保留 `$Z/backup/tune/latest.pt` 和第 50 批的 `candidate.pt`。两条分支均停止更新。下一步仅复核和归档。

## 12 月 27 日　R2-2 主分支第 100 批早停

第 8050 批恢复策略的新增列解冻。第 50 批 1 ms 初筛平地 69/69、驻车 18/18、水平盘道路 34/48，但 12° 上坡锁存从 16/20 降至 14/20。第 100 批 630 mm 固定质量随动盘出现 25 Hz 告警，共模幅值 2.24 rad/s，停车位移 P90 从 733 变成 1019 mm。保存断点 `$Z/primary/tune/latest.pt`，不再续训此分支。依次执行 `python rl/v8_stop_tune.py "$Z/primary" --limit 50`、`python rl/v8_stop_tune.py "$Z/primary" --limit 500`。自由球入口此前只接收原维数，已修正并验证两个步长的零新增权重轨迹等价。下一步复核两份权重，并用第 6700 批做唯一一次短对照，最多 500 批。

## 12 月 27 日　R2-1 双 Q 预热完成

D250 固定球，8050 批 EMA。依次用 `python rl/v8_stop_train.py "$Z/primary"`、`python rl/v8_stop_probe.py "$Z/primary"`、`python rl/v8_stop_pairs.py "$Z/primary/q_pairs.npz"` 和 `python rl/v8_stop_q.py "$Z/primary"`。这里 `Z=run/v82r2-1q6zZ6wE`。921600 拍，预热 12000 步后上坡单拍方向 39/96，再用成对探索预热 1500 步后 50/96，仍然偏弱。修复重复写断点时报字段冲突，45 项测试通过。见 [R2-1](docs/V8-Stop.md)、`primary/ready.pt`、`primary/q-direction.tsv`。下一步只解冻停车输入和探索头，先跑 50 批查 25 Hz 振荡。

## 12 月 27 日　R2-0 恢复与停车观测已核对

[方案及判据](docs/V8-Stop.md)。D250 固定球，原 SAC 第 8050、6700 批分别加三个零初始化输入，350 场与原筛查逐字节相同。原生 124 项、接口自测、45 项相关测试通过，含双步长边界、镜像、真值隔离、截断及 CPU/GPU 断点恢复。执行 `cmake --build build-rl --target v76_native v76pure_native --parallel 6`、`cmake --build build --parallel`、`ctest --test-dir build --output-on-failure`、`PYTHONPATH=build-rl:rl:tools python -m unittest -v test_v8_stop test_v8 test_v8r test_v8_restore test_v8_select test_v8_eval test_v76pure`。现场 `run/v82r2-1q6zZ6wE`，邻坡基线在 `run/v82-margin-n7ABbtfs`。下一步重建 8050 的回放池并预热双 Q，尚未微调策略。

## 12 月 27 日　明确后续纯强化学习的选模规则

已更新仓库根目录的 `AGENTS.md`、[训练手册](docs/Training.md#选模与微调)和 [V8 方案](docs/V8-Plan.md)。每种算法从零起步后可以从同一算法的中间模型继续练。用开发集选稳定候选，原来的等步数、等耗时成绩单独保留。已核对训练入口和权重文件。本次只改文档，未启动训练，未修改既有评测结论。

## 12 月 27 日　中间模型复核结束，未放行新底盘

[报告与曲线](docs/V8-Selection.md) · [归档及复测命令](reference/rl-v82screen/README.md)。D250，原 V8-2R 种子 2014000000。96 份固定球 EMA 中，12° 上坡停车最好也只跑满并锁存 18/20，按事前条件回放没有触发早停。第 6,700 批接上旧托盘后自由球道路 33 / 31，驻车 11 / 11。第 8,050 批道路 32 / 31，驻车 14 / 13。第 5,950 批道路 31 / 31，驻车 0 / 0。每项依次是 1 / 0.5 ms。未重训，未启用新权重，正式等耗时与末批对照不变。下一步建议分别定位零指令下锁存前慢溜、锁存后振荡。

输出在 `run/v82-screen-PNRzLTSG`。前两次嵌套调用在第一份全量表写出前收到 SIGTERM，原因未确定，未采用中断数据。直接分进程执行 `rl/v8_eval.py eval`，完整结果在 `verified/`。用 `rl/v8_candidates.py` 核对并汇总，6,700 批独立复跑逐字节相同。67 项相关测试通过，日志 `units-final.log`。未使用公开或盲测清单。复核先执行 `(cd reference/rl-v82screen && sha256sum --quiet -c SHA256SUMS)`，再执行 `PYTHONPATH=build-rl:rl:tools python reference/rl-v82screen/audit.py`。

## 12 月 27 日　96 份 EMA 完成 1 ms 初筛

D250 固定球，1 ms，每份 175 场。[初筛结果](docs/V8-Selection.md)和[原始权重及逐场表](reference/rl-v82screen/screen/)已归档。96 份解包后均与原始 EMA 逐字节一致。7 份达到初筛条件，只有第 6,650～6,750 批连续达标。没有一次上坡停车跑满且锁存 20/20，未触发早停。用 `python rl/v8_select.py pack run/v82r-gGs3ZU2x/sac run/v82-screen-PNRzLTSG/scan run/v82-screen-PNRzLTSG/report` 固定候选 6,700、8,050、5,950，下一步逐个用 `rl/v8_eval.py eval` 核对双步长和自由球。

## 12 月 27 日　筛选程序核对完成

`python rl/v8_rescreen.py run/v82r-gGs3ZU2x/sac run/v82-screen-PNRzLTSG/anchors --anchors` 两份已知对照各 175 场和原评测共同字段逐项相同。第 6,650 批 12° 上坡 20 场完赛但只有 9 场末拍锁存，停车位移中位数 684 mm。第 9,750 批的 8 场倾倒均触发 25 Hz 告警。新增抽检按批号顺序判断是否建议停训，未修改原训练器。65 项相关测试通过（`run/v82-screen-PNRzLTSG/units2.log`），未执行会读公开清单或留出集的测试。下一步用同一入口复跑其余 94 份，再执行 `rl/v8_select.py pack`。

## 12 月 27 日　开始复核 V8-2R 中间模型

[筛选办法](docs/V8-Selection.md)已固定。单种子 2014000000，取第 5,000～9,750 批共 96 个 EMA，先用固定球 1 ms，候选再做双步长和自由球。已核对 `reference/rl-v8` 和 `reference/rl-v82r` 的 SHA256SUMS，`cmp` 确认 6,650、9,750 批与原归档一致。结果写入 `run/v82-screen-PNRzLTSG`。这是新增开发复核，原正式末批结果不变。不开训练，不使用公开或盲测清单。

## 12 月 27 日　V8-2R 双步长复测完成

D250，种子 2014000000，固定球修正版 SAC，末批 EMA。两档依次为 1 / 0.5 ms。固定球四种摆盘各 69/69，3 m/s 速度 MAE 0.01441 / 0.01423 m/s，水平盘道路 33 / 33 场，驻车 16 / 14 辆。接入 V7.6 组合托盘后平地 68 / 68 场、道路 32 / 32 场、驻车 14 / 13 辆，固定 30 场球距 RMS 9.35 / 9.40 mm。未过自由球 M3 全部门槛，630 mm 固定质量车低速停车失分。

重点风险是 12° 固定球上坡停车。两档各 8/20 倾角越界，原版无越界。730、830 mm 在两种质量模式、两种摆盘上均先锁存，再出现轮矩饱和，最后才触及位移观测限幅。见[逐拍记录](reference/rl-v82r/parking/)。12° 下坡原始策略 Q 排序从 8/40 提到 21/40，仍不稳定。不能用坡中跟速改善替代坡停验收。

现场在 `run/v82r-gGs3ZU2x`。用 `rl/v8_eval.py budgets` 固定等时点第 6,650 批，`eval`、`compare` 和 `rl/v8_compare.py` 独立复测两遍，结果逐字节相同。两份权重、训练曲线、双 Q 与复核入口见[归档](reference/rl-v82r/README.md)。下一次先执行 `(cd reference/rl-v82r && sha256sum --quiet -c SHA256SUMS)`。训练已停止，不回选中间权重。

## 12 月 27 日　V8-2R-2 完成训练

`python rl/v8_train.py run/v82r-gGs3ZU2x/sac sac --revised --continue-sac` 从第 1,851 批续到 9,750 批。累计 59,904,000 步、4,917.01 秒。初始网络、课程和原版一致。末批 1 ms 抽检复测逐字节一致。驻车 16/18，3 m/s 速度 MAE 0.01441 m/s，水平盘道路通过 33/48。详见[训练复核](docs/V8-2R.md)。下一步用 `rl/v8_eval.py eval` 核对末批和第 6,650 批等时对照。

## 12 月 27 日　V8-2R-1 到达 1,850 批

在 `run/v82r-gGs3ZU2x` 执行 `python rl/v8_train.py run/v82r-gGs3ZU2x/sac sac --revised`。D250 固定球，种子 2014000000，耗时 842.05 秒。1 ms 抽检实际驻车 18/18，3 m/s 十车 MAE 0.00952 m/s，水平盘道路 32/48、完赛 41/48。第 1,550 批高杆车滑行与第 1,850 批坡停退步见[短训复核](docs/V8-2R.md)。复测和新进程恢复均一致。下一步从同一断点续训，在原命令后加 `--continue-sac`，到 9,750 批停止训练。

## 12 月 27 日　V8-2R-0 已通过

D250 固定球，复用原版第 1,850 批只做离线分析。Huber 使最大十条损失占比从 57.7% 降到 28.7%。20° 下坡混合三步估值的方向一致数 28/40，原单步 11/40。实测 54 项测试和 51 批预检通过，见[方法和边界](docs/V8-2R.md)。现场 `run/v82r-gGs3ZU2x` 保存 `tests.log`、`restore-old.log`、`smoke.log`。下一步 `python rl/v8_train.py run/v82r-gGs3ZU2x/sac sac --revised`，从零到 1,850 批再核对。

## 12 月 27 日　V8-2R 诊断边界

在 `run/v82r-gGs3ZU2x` 复算旧坡道探针，与 `run/v82-audit-koBhqZ6a/summary.txt` 逐字节相同。旧 V8 归档和复查数据的 SHA-256 全部通过。已修正 `rl/v8_bench.py` 的 16 步超时边界，`python -m unittest -v test_v8` 六项通过，见 `test-boundary.log`。原版单步训练及其成绩不变。下一步按[同课程复核方案](docs/V8-2R.md)做旧经验离线检查。

## 12 月 26 日　V8-2 训练后复查

本次只做了诊断。D250 固定球，种子 2014000000，取 SAC 第 9,750 批原始策略和双 Q。每个坡度用十种构型、四个时刻，比较共模动作一拍加减一个标准差后的 8 秒折扣回报。6°、12°、20° 下坡的动作排序与双 Q 较小值分别有 26、8、25 组一致，各 40 组。这些时刻来自同一批轨迹。12° 的结果值得复核，尚不能据此解释正式 EMA 的下坡超速。

已确认 `rl/v8_bench.py` 的 16 步诊断可能跨过局内超时复位，按逐局记录估算涉及 807 / 1,057,680 个窗口。正式 SAC 使用单步目标。下次先用超时与物理失败的边界样例验证诊断，再复核动作排序。梯度裁剪和分组熵差异仅为线索。尚未修代码、改配方或重训。

探针、日志和逐项数据保存在本机 `run/v82-audit-koBhqZ6a/`，用 `python run/v82-audit-koBhqZ6a/summary.py` 复算已有日志。重放依赖本机 `run/v82-sBTCp4OH/sac/optimizer.pt`。正式成绩和末批 EMA 保持不变。

## V8-2 双步长复核与结论

D250，种子 2014000000，PPO 和均匀 SAC 各 9,750 批、59,904,000 步。正式权重只用末批 EMA。耗时 3,262.58 和 3,510.50 秒。两档依次列 1 ms、0.5 ms。

- 固定球四种摆盘平地两组均为 69/69。PPO 驻车 6/18、SAC 17/18，失分均为位移超限。3 m/s 速度 MAE 分别 0.01632 / 0.01638 和 0.03666 / 0.03668 m/s。水平盘道路 PPO 33 / 32 场通过，SAC 32 / 31 场通过，各有 48 场。两组都未达到水平盘 35 场的研究目标。
- 1 ms 上坡中段速度 MAE 由 PPO 的 0.363 降到 SAC 的 0.097 m/s，下坡由 0.272 升到 0.341 m/s。SAC 改善了 6° 上坡停车，但 12° 上坡 8/20 未锁存。
- 组合托盘自由球两档均为 PPO 平地 69/69、道路 29/48，SAC 平地 67/69、道路 30/48。SAC 两辆短杆车转向超标。固定 30 场球距 RMS 均值分别 9.54 / 9.56 和 8.97 / 8.95 mm。相同耗时下 SAC 第 9,200 批通过 28 / 29 场，没有超过 PPO。两组都未超过旧组合的 31/48。

在 `run/v82-sBTCp4OH` 用 `rl/v8_eval.py budgets` 核对课程和初始动作网络逐字节一致。用 `rl/v8_eval.py eval`、`compare` 与 `rl/v8_compare.py` 在 `a/`、`b/` 两个新目录复测。两组末批及 SAC 等时点各 1,954 条记录，逐场文件和配对统计逐字节一致。新进程首轮报错、训练中的驻车滑移和 GPU 背景负载见报告。复核入口为 `(cd reference/rl-v8 && sha256sum --quiet -c SHA256SUMS)`，完整命令见[归档重放](docs/V8-Chassis.md#直接用归档权重重放)。本轮不再扩训或选模。

## V8-2 同课程 PPO 训练

在 `run/v82-sBTCp4OH` 执行 `python rl/v8_train.py run/v82-sBTCp4OH/ppo ppo`，PPO 独立从零训练 9,750 批，用时 3,262.58 秒。口径、种子、初始均值和课程与 SAC 对齐。[PPO 归档](reference/rl-v8/ppo/)四份关探索抽检逐字节一致。1 ms 水平盘道路通过 33/48、完赛 40/48，驻车 6/18，最差 44.80 mm，3 m/s 十车速度 MAE 0.01632 m/s。

## V8-2 均匀回放 SAC 已到末批

在 `run/v82-sBTCp4OH` 执行 `python rl/v8_train.py run/v82-sBTCp4OH/sac sac --continue-sac`，累计 9,750 批、59,904,000 步、3,510.50 秒。D250 固定球，种子 2014000000。[末批归档](reference/rl-v8/sac/)独立抽检四份文件逐字节一致。1 ms 水平盘道路通过 32/48、完赛 41/48，驻车 17/18，1,030 mm 线密度车 10.75 mm 超限。3 m/s 十车速度 MAE 0.03666 m/s，高于研究目标 0.020。训练中高杆驻车发生过大幅滑移，[逐拍回放](docs/V8-Chassis.md#sac-末批与训练中的驻车异常)保留诊断。

## V8-1 短训通过稳定性检查，驻车精度未达标

D250 固定球，1 ms，种子 2014000000。在 `run/v81-bpJgcpb2` 运行 `python rl/v8_train.py run/v81-bpJgcpb2/sac sac`。第 1,850 批经验池已全部是满难度，耗时 617.44 秒。EMA 关探索后 18/18 锁存且站满，位移小于 10 mm 的为 0/18，最差 3.73 m。3 m/s 十车完赛，速度 MAE 0.0344 m/s。20° 上坡 10/10、下坡 8/10 完赛。开发道路通过 30/48、完赛 40/48。Q 和轮端饱和未触发熔断。四份抽检逐字节复现。见[短训报告](docs/V8-Chassis.md#v8-1能站住驻车却有明显漂移)及[归档](reference/rl-v8/short/)。

第 1,851 批首次恢复时新进程跳过 cuBLAS 初始化。保留 `run/v81-bpJgcpb2/sac/error.*`，未发生非有限数或模型崩盘，尚未更新任何参数。修正进程预热后 `python rl/test_v8_restore.py run/v81-bpJgcpb2/sac` 核对原始现场与 48 次普通和图更新逐位一致。另有 43 项工具、5 项 V8 测试通过。[错误记录和复核摘要](reference/rl-v8/restore/)可查。

从第 1,850 批另存的现场继续，使用同一份经验、随机流、优化器和权重。正式结果只取第 9,750 批 EMA。

## V8-0 已通过

D250 固定球、1 ms，预检种子 2014100000。[报告](docs/V8-Chassis.md)和[逐项证据](reference/rl-v8/preflight/)记录了双 Q、镜像、真值隔离、时间截断、坡停回算和吞吐。工作目录 `run/v80-AYIl2HKt`。SAC、PPO 独立初始化的动作均值和 51 批课程逐字节相同。短测的第 51 批 EMA 都还站不稳。施加相同探索尺度的旧模型标定能同时锁存驻车和完成高速驾驶。预检权重不进正式训练。

在 TrayBot-C 下按[预检命令](docs/V8-Chassis.md#复核命令)复测。构建与 CTest 两套通过 123、155 项，额外通过 43 项 Python 工具和 35 项训练测试。跳过会读公开或盲测清单的 `PythonReports`、`TeacherHold`，单跑范围内的工具测试。只在开发数据上核对 V7.6，组合托盘 386 场、两个来源模型各 234 场均与原记录一致。

正式种子 2014000000，预热 8 批，48 × 1,024 均匀回放。出现[约定的熔断](docs/V8-Plan.md#本轮的比较口径与停止条件)立即保存现场，不擅自继续。

## V7.6 解决了什么

底盘在同一轮训练里练习平地和道路。托盘行驶时用 2a，停稳后切到 Split 的驻车分支。底盘训练种子 1660000000，托盘训练种子 1662000000，随机流 0。车上只有一套托盘策略在当前拍运行。

- 1 ms 和 0.5 ms 下，平地 69/69、站立抗扰 24/24、标准档 20/20。128 秒驻车从原版 2a 的 5/18 提高到 18/18。最差净位移 3.74 mm，末 24 秒俯仰标准差最高 0.109°，分别低于 10 mm 和 0.20°。
- 运动档仍为 0/4。驾驶场的飞智手柄实录能跑完，但球距峰值达 149.47 / 160.36 mm。没有做本版实体手柄实驾、多训练种子对照和桌面负载测试。
- 240 场盲测的常规、挑战、边界分别通过 96/104、62/104、9/32。挑战组比 V2.1 少过 24 场。39 场完赛失分中，36 场速度误差超限。上坡平均慢 0.169 m/s，下坡平均快 0.141 m/s。

## V7.6 开发复测

在 `TrayBot-C/` 下执行 `PYTHONPATH=build-rl:rl:tools python rl/v8_baseline.py`。这次只核对开发记录，不启动会读取正式清单的旧验收入口。

[最近一轮的完整命令和数据清理记录](docs/archive/status/v76-tray.md)含本机恢复方法。清理后开发目录占用约 7.89 GiB。保留手柄原始输入、归档和去重清单指向的源文件。

## 文档维护

- 2026-12-26　按实验阶段拆分历次交接，将中间实验移入 `docs/archive/`。保留当时的命令、失败记录和证据，当前进度只列最近的验收和续做入口。
- 2026-12-26　重写首页和工程手册，分列驾驶、测试与训练环境。在 `run/docs-g9RROFAp` 核对 12° 混合路的四组成绩，V2.1 回放 16,000 帧一致。机械基线、V7.6 归档摘要及上面的 468 场复核均通过。
- 2026-12-26　[路线图](Roadmap.md)统一使用公开 352 场。按归档 TSV 核对了 12 组配置的 36 个分层成绩和首页 6 个盲测成绩。独立源码目录运行 `bash restore.sh --gui`，无窗口版 124 项、桌面版 128 项 CTest 全部通过，首页无窗口示例复测通过。保留 `logs/docs-clean-k7vn1GwV/` 下的构建日志和本轮评分摘要，清理临时构建和逐帧文件。未启动训练或实体试驾。
- 2026-12-26　更新仓库开发约定，补齐训练、模型冻结与盲测要求。恢复根目录的 `TrayBot-V1-V2.sha256`，与 `v2.0.0` 标签一致。将[原始审核报告](docs/archive/ReviewReport.md)与[逐项复查](docs/AuditFollowup.md)关联。
- 2026-12-26　[首页](../README.md)补齐 V1 至 V7.6 的方法和取舍。以公开清单的工况编号对齐 14 份策略的 4,928 条记录，按全部 156 场常规路测的 `ball_rms_mm` 等权求均值。逐项核对 12 行公开结果和 4 行盲测结果，未重跑训练或盲测。
