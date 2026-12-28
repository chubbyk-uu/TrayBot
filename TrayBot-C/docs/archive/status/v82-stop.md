# V8 底盘选模、坡停微调与回报方向

> 本文保留当时的配置和判断。当前版本见[两轮车里程碑](../../D250-Milestone.md)。历史命令从 `TrayBot-C/` 运行。

**2026 年 12 月 27 日，V8-2R3 Step 1A/1B 完成，底盘坡停微调按门控止损，保留第 8050 批底盘，下一步转入 SAC 自由球托盘训练。** 扩充未锁存上坡后溜样本至 56,784 拍（215 场景 / 324 轨迹）并同池对比四组在线 Critic（3/16/32 步 Retrace 与无截断 32 步近策略回报）后，四组在独立未锁存后溜验证集上正确率均仅 20%～24%（`mean_dq = +0.11～+0.15, t = +15.7～+26.6`，与真实回报差 `-0.033, t = -4.95` 显著反号），未达 70% 门槛，未启动 Step 2。没有更改评分、默认控制器或公开/盲测清单。

[长期信用分配验证](../v8/V8-R3.md) · [本轮证据](../../../reference/rl-v82r3/) · [停车微调](../../V8-Stop.md) · [修正版复核](../../V8-2R.md) · [原版报告](../../V8-Chassis.md) · [V8 方案](../../V8-Plan.md) · [最近一次完整验收 V7.6](../../V76-Accept.md) · [文档目录](../../README.md) · [历次交接](README.md)

## 12 月 27 日　V8-2R3 Step 1A/1B Critic 横评与底盘止损

D250 固定球，1 ms，冻结第 8050 批 SAC 底盘 EMA（新增 3 维停车观测权重全零），严格隔离训练（`2014930000`）、独立验证（`2014960000`）和配对参照（`2014970000`）种子。Step 1A 采 1,179,648 拍（256 拍分段，每组 24 路随机坡停 + 24 路常规驾驶驻车），含 56,784 拍未锁存后溜。独立验证集 29 对未锁存后溜实测真实回报差在 20～60 ms 为正（`+0.0114/+0.0099`，29/29 与 21/29），160 ms 过零，320 ms～8.00 s 转为显著负值（`-0.0120` 至 `-0.0349`，`t = -4.79 ~ -5.24`）。

Step 1B 同池训练 10,000 步（批量 512）：`retrace_3 (λ=0.90)`、`retrace_16 (λ=0.97)`、`retrace_32 (λ=0.99)`、`nstep_32` 在未锁存后溜 2.56 s / 8.00 s 正确率分别为 23.3%/24.1%、23.3%/24.1%、20.0%/24.1%、23.3%/24.1%，上坡强信号最高仅 63.0%（`nstep_32` 8 s），全部低于 70% 门槛；且 `8050+50 EMA` 偏移下 32 步 Retrace 在未锁存后溜的有效长度跌至 1.81 步（放宽静区下界 3.3 倍仍为 2.10 步）。仅依赖仿真器同态分叉的 `paired_diag` 诊断参照在未锁存后溜翻正至 90.0% / 86.2%（`dq = -0.0142, t = -4.66`），但上坡强信号仅 44.2% / 33.3%。详见[报告](../v8/V8-R3.md)。

现场 `run/v82r3-step1/`，紧凑汇总归档至 `reference/rl-v82r3/` 并通过 SHA-256 校验。运行 `PYTHONPATH=build-rl:rl:tools python -m unittest -v test_v8_r3 test_v8_stop test_v8r test_v8 test_v8_select`，33 项测试全部通过。下一步保留第 8050 批 SAC 底盘，启动双分支 SAC 自由球托盘训练。

## 12 月 27 日　R2-3 双步长复核与归档

D250，固定球 SAC 同一原始种子 2014000000。两分支各取第 50 批和触发早停的末批，共四份。固定球四种平地各 69/69、驻车 18/18、3 m/s 速度误差均低于 0.020 m/s，但 12° 上坡位移 P90 由 733 / 734 增至 1019 / 1020 mm，备选由 962 / 961 增至 2439 / 2447 mm。两分支末批分别出现 1 / 0、5 / 6 场 25 Hz 告警。8050 + 50 仅水平盘道路多过一场，接原 V7.6 托盘仍为 32 / 31，长驻车 13 / 13。详见[报告](../../V8-Stop.md)。当前不再追加训练。

现场 `Z=run/v82r2-1q6zZ6wE`。各权重依次执行 `rl/v8_eval.py eval`、`rl/v8_stop_check.py`、`rl/v8r_parking.py`，命令见[数据说明](../../../reference/rl-v82r2/README.md)。执行 `python rl/v8_stop_effect.py "$Z"`，从 `run/v82-margin-n7ABbtfs/stops.tsv` 复制原始 400 场到 `$Z/parents.tsv`，再执行 `python rl/v8_stop_report.py "$Z" reference/rl-v82r2`。重复归档逐字节一致。用归档的 8050 + 100 权重重跑双步长坡停和邻近坡度共 240 场，结果逐字节相同，见 `$Z/replay-F63MzjJc`。90 项相关测试通过，日志 `$Z/verified.log`，未运行涉及公开或盲测清单的测试。复核先用 `(cd reference/rl-v82r2 && sha256sum --quiet -c SHA256SUMS)`，再按数据说明复现主分支振荡。

## 12 月 27 日　R2-2 备选分支也触发早停

D250 固定球，第 6700 批 EMA，微调随机流 2014670000。复用主分支流程，把输出换为 `$Z/backup`，预热采样和配对采样各加 `--start 6700`，执行 `python rl/v8_stop_tune.py "$Z/backup" --limit 500`。第 50、100、150 批的 12° 上坡锁存分别为 9、3、8 场，位移 P90 从原来的 962 mm 增至 2439 mm。第 150 批有 5 场 25 Hz 告警。保留 `$Z/backup/tune/latest.pt` 和第 50 批的 `candidate.pt`。两条分支均停止更新。下一步仅复核和归档。

## 12 月 27 日　R2-2 主分支第 100 批早停

第 8050 批恢复策略的新增列解冻。第 50 批 1 ms 初筛平地 69/69、驻车 18/18、水平盘道路 34/48，但 12° 上坡锁存从 16/20 降至 14/20。第 100 批 630 mm 固定质量随动盘出现 25 Hz 告警，共模幅值 2.24 rad/s，停车位移 P90 从 733 变成 1019 mm。保存断点 `$Z/primary/tune/latest.pt`，不再续训此分支。依次执行 `python rl/v8_stop_tune.py "$Z/primary" --limit 50`、`python rl/v8_stop_tune.py "$Z/primary" --limit 500`。自由球入口此前只接收原维数，已修正并验证两个步长的零新增权重轨迹等价。下一步复核两份权重，并用第 6700 批做唯一一次短对照，最多 500 批。

## 12 月 27 日　R2-1 双 Q 预热完成

D250 固定球，8050 批 EMA。依次用 `python rl/v8_stop_train.py "$Z/primary"`、`python rl/v8_stop_probe.py "$Z/primary"`、`python rl/v8_stop_pairs.py "$Z/primary/q_pairs.npz"` 和 `python rl/v8_stop_q.py "$Z/primary"`。这里 `Z=run/v82r2-1q6zZ6wE`。921600 拍，预热 12000 步后上坡单拍方向 39/96，再用成对探索预热 1500 步后 50/96，仍然偏弱。修复重复写断点时报字段冲突，45 项测试通过。见 [R2-1](../../V8-Stop.md)、`primary/ready.pt`、`primary/q-direction.tsv`。下一步只解冻停车输入和探索头，先跑 50 批查 25 Hz 振荡。

## 12 月 27 日　R2-0 恢复与停车观测已核对

[方案及判据](../../V8-Stop.md)。D250 固定球，原 SAC 第 8050、6700 批分别加三个零初始化输入，350 场与原筛查逐字节相同。原生 124 项、接口自测、45 项相关测试通过，含双步长边界、镜像、真值隔离、截断及 CPU/GPU 断点恢复。执行 `cmake --build build-rl --target v76_native v76pure_native --parallel 6`、`cmake --build build --parallel`、`ctest --test-dir build --output-on-failure`、`PYTHONPATH=build-rl:rl:tools python -m unittest -v test_v8_stop test_v8 test_v8r test_v8_restore test_v8_select test_v8_eval test_v76pure`。现场 `run/v82r2-1q6zZ6wE`，邻坡基线在 `run/v82-margin-n7ABbtfs`。下一步重建 8050 的回放池并预热双 Q，尚未微调策略。

## 12 月 27 日　明确后续纯强化学习的选模规则

已更新仓库根目录的 `AGENTS.md`、[训练手册](../../Training.md#选模与微调)和 [V8 方案](../../V8-Plan.md)。每种算法从零起步后可以从同一算法的中间模型继续练。用开发集选稳定候选，原来的等步数、等耗时成绩单独保留。已核对训练入口和权重文件。本次只改文档，未启动训练，未修改既有评测结论。

## 12 月 27 日　中间模型复核结束，未放行新底盘

[报告与曲线](../../V8-Selection.md) · [归档及复测命令](../../../reference/rl-v82screen/README.md)。D250，原 V8-2R 种子 2014000000。96 份固定球 EMA 中，12° 上坡停车最好也只跑满并锁存 18/20，按事前条件回放没有触发早停。第 6,700 批接上旧托盘后自由球道路 33 / 31，驻车 11 / 11。第 8,050 批道路 32 / 31，驻车 14 / 13。第 5,950 批道路 31 / 31，驻车 0 / 0。每项依次是 1 / 0.5 ms。未重训，未启用新权重，正式等耗时与末批对照不变。下一步建议分别定位零指令下锁存前慢溜、锁存后振荡。

输出在 `run/v82-screen-PNRzLTSG`。前两次嵌套调用在第一份全量表写出前收到 SIGTERM，原因未确定，未采用中断数据。直接分进程执行 `rl/v8_eval.py eval`，完整结果在 `verified/`。用 `rl/v8_candidates.py` 核对并汇总，6,700 批独立复跑逐字节相同。67 项相关测试通过，日志 `units-final.log`。未使用公开或盲测清单。复核先执行 `(cd reference/rl-v82screen && sha256sum --quiet -c SHA256SUMS)`，再执行 `PYTHONPATH=build-rl:rl:tools python reference/rl-v82screen/audit.py`。

## 12 月 27 日　96 份 EMA 完成 1 ms 初筛

D250 固定球，1 ms，每份 175 场。[初筛结果](../../V8-Selection.md)和[原始权重及逐场表](../../../reference/rl-v82screen/screen/)已归档。96 份解包后均与原始 EMA 逐字节一致。7 份达到初筛条件，只有第 6,650～6,750 批连续达标。没有一次上坡停车跑满且锁存 20/20，未触发早停。用 `python rl/v8_select.py pack run/v82r-gGs3ZU2x/sac run/v82-screen-PNRzLTSG/scan run/v82-screen-PNRzLTSG/report` 固定候选 6,700、8,050、5,950，下一步逐个用 `rl/v8_eval.py eval` 核对双步长和自由球。

## 12 月 27 日　筛选程序核对完成

`python rl/v8_rescreen.py run/v82r-gGs3ZU2x/sac run/v82-screen-PNRzLTSG/anchors --anchors` 两份已知对照各 175 场和原评测共同字段逐项相同。第 6,650 批 12° 上坡 20 场完赛但只有 9 场末拍锁存，停车位移中位数 684 mm。第 9,750 批的 8 场倾倒均触发 25 Hz 告警。新增抽检按批号顺序判断是否建议停训，未修改原训练器。65 项相关测试通过（`run/v82-screen-PNRzLTSG/units2.log`），未执行会读公开清单或留出集的测试。下一步用同一入口复跑其余 94 份，再执行 `rl/v8_select.py pack`。

## 12 月 27 日　开始复核 V8-2R 中间模型

[筛选办法](../../V8-Selection.md)已固定。单种子 2014000000，取第 5,000～9,750 批共 96 个 EMA，先用固定球 1 ms，候选再做双步长和自由球。已核对 `reference/rl-v8` 和 `reference/rl-v82r` 的 SHA256SUMS，`cmp` 确认 6,650、9,750 批与原归档一致。结果写入 `run/v82-screen-PNRzLTSG`。这是新增开发复核，原正式末批结果不变。不开训练，不使用公开或盲测清单。
