# V4 学生驾驶与专家纠错

[历次交接](README.md) · [当前进度](../../../STATUS.md)

## 2026-12-22 · V4-DAgger 冻结

[第三轮](../v4/V4-E25G.md)三颗种子保持 17,940 次更新，两档均过 131/144，无退步和提前终止。D250、200 Hz、285 维、标记 2，主模型 `reference/rl-e25g/bounded-1249002.npz` 两档均过 44/48。原始 F1 留在 reference/rl-e25f。实测目录 `z=run/e25g-OzomZVwl`。分步运行 `bash tools/dagger-second.sh --recovery` 的采集与训练、`rl/bc_eval.py` 两档复测和 `python rl/recovery_eval.py --run "$z" --out "$z/g-eval" > "$z/g-eval.log" 2>&1`。归档复测到 verify，逐场结果一致。原生 118/118、Student 6/6、Python 53/53。120 个可重建输入核对哈希后清理，保留失分轨迹。下一步从冻结模型扫描探索噪声，预热 Critic。

## 2026-12-22 · E2.5-G 复核过障恢复

D250，带保护 F1 三颗种子 1249001～1249003。用 `z=run/e25g-OzomZVwl`，`python rl/check_heading.py --out "$z/bounded" > "$z/bounded.log" 2>&1` 核对 294 组一致，权重存入 reference/rl-e25f。重建 build-rl 后执行 `python rl/recovery_gap.py --weights "$z/bounded" --out "$z/gap" > "$z/gap.log" 2>&1`，562 个窗口。两档失分 41 次，在 4.5 秒切换到 200 Hz 教师后有 14 次达标，接管不计分。[报告](../v4/V4-E25G.md)和 reference/rl-e25g/recovery.tsv。下一步补一次全新恢复样本，仍按原门槛复测。

## 2026-12-22 · E2.5-F 连续转弯复测结束，后续先用带积分保护的 F1

D250，200 Hz，训练种子 1249001～1249003，左右 S 弯 920110、920111，两档步长。用 `python rl/check_turns.py --out "$z/turns-final" > "$z/turns-final.log" 2>&1`，`z=run/e25f-5emIB8rk`。每次连续执行六轮 16 秒指令。原有限路面上两版各 12 次均在第二段驶出 ±19 m 横向边界，越界早于航向饱和至少 3.45 秒。保留全部失败，从越界前半秒到终止的轨迹在 turns-final。另用无限平面比较，F1 和保护版各 12 次全部完成 96 秒，各段指标一致。最大累计误差 0.1071 rad，未触及 ±1 rad。无限平面结果不计入开发成绩。长时间实体手柄驾驶和有路面支撑时的闭环退饱和未测。

[抗振结论与复现步骤](../v4/V4-E25F.md)，[全部连续转弯记录](../../../reference/rl-e25f/turns.tsv)。新增长测后原生 118/118、采样工程 Student 相关测试 6/6、Python 53/53 通过。下次按报告创建新目录后，运行 `python rl/check_heading.py --out "$z/bounded" > "$z/bounded.log" 2>&1` 生成保护版并复核 294 组一致性。重点查入障后的欠速和稳球取舍。仍未冻结 V4，未启动 PPO，默认控制器未变。

## 2026-12-22 · E2.5-F 航向积分保护

F1 新副本把航向累计量限于网络可见的 ±1 rad，权重标记 2。旧标记 1、漏积分和无航向模型均保留。实跑 `python rl/check_heading.py --out "$z/bounded" > "$z/bounded.log" 2>&1`，`z=run/e25f-5emIB8rk`。D250、200 Hz、三颗种子和两档步长，288 组开发路测和 6 组站立，[940,800 拍](../../../reference/rl-e25f/bounded.tsv)输入输出和全部评分一致。合成角速度误差测试覆盖四次换向和复位，反向后一个决策周期退出饱和。下一步连续多次跑 S 弯，不复位，检查累计误差。

重建 build 和 build-rl，`ctest --test-dir build --output-on-failure` 118/118，`ctest --test-dir build-rl --output-on-failure` 128/128，Python 53/53、接口自测通过。三颗带保护模型 C++ 与 PyTorch 输出差异最大 5.37×10⁻⁷。另用 24 场训练和 24 场验证，`python rl/bc.py --bounded --data "$z/small" --out "$z/small-bc" --epochs 2 --hz 200` 跑通导出、监督评估和原生推理。两轮短训只检查接口，数据核对哈希后已清理。

## 2026-12-22 · E2.5-F 复核航向和跟速

同一组 D250、200 Hz、三颗种子和两档步长。对 F0、F1 实跑 `python rl/check_f1.py --out "$z/controls" > "$z/tracking.log" 2>&1`，`z=run/e25f-5emIB8rk`。576 次与归档评分一致，[航向累计量](../../../reference/rl-e25f/tracking.tsv)均低于 1 rad。F1 正常步长 21 次失分全部以欠速为主，5～5.8 秒速度 MAE 为 0.1989 m/s。0.5 ms 的日志缺少每毫秒的第二步，半步长只用原生评分。下一步单独验证持续同向偏差后的航向积分退饱和。

## 2026-12-22 · E2.5-F 两档抗振复测完成

D250、200 Hz、285 维输入。训练种子 1249001～1249003，开发 920100～920147，原地 920099。四组两档共 1,152 次开发路测全部完赛。1 / 0.5 ms 步长的通过数每档满分 144，F0 为 121 / 121，F1 为 123 / 124，F2 为 118 / 117，F3 为 123 / 123。后续先用 F1，只在训练时给历史力矩加噪声。停车球距 RMS 从 9.98 降到 1.32 mm，入障一秒从 21.27 增到 22.52 mm。左右单轮过槽 12/12。F1 未过的 41 次均有速度 MAE 超过 0.10 m/s，一次偏航也超标。未使用公开清单和最终留出集，未启动 PPO。

[结果与复测](../v4/V4-E25F.md)，归档 `reference/rl-e25f/`。在 `z=run/e25f-5emIB8rk` 分步执行 `bash tools/dagger-second.sh --vibration` 中的采集、训练与两档 `rl/bc_eval.py` 命令。汇总实跑 `python rl/eval_dagger.py --vibration --run "$z" --out "$z/evaluation" --jobs 24 > "$z/eval.log" 2>&1`。复核到 `$z/recheck`，除耗时外七张表一致。保留 new-normal、new-half 关键轨迹及 evaluation 站立轨迹。120 份输入与上轮哈希一致，清理了 6.53 GiB 可重建数组。Python 53/53 和 StudentSampler 通过，脚本通过语法检查，各段已分步执行。

下一次用 `python rl/bc_eval.py --out "$z/normal" reference/rl-e25f/noise-1249001.npz > "$z/normal.log" 2>&1` 复测（用报告里的新目录和环境）。本次归档复测到 verify，原地通过、40/48、48 场完赛，逐场表与训练输出一致。接着复核累计航向和跟速失分。

## 2026-12-22 · E2.5-F 九个抗振模型已重训复核

D250，285 维输入，200 Hz 出力，训练种子 1249001～1249003。沿用第二轮 C 组的权重配比、初始化和抽样顺序。各模型更新 17,940 次，训练和重训命令分别用 `python rl/dagger_second.py --vibration --run "$z" --out "$z/models" > "$z/train.log" 2>&1` 和同参数输出到 `$z/repeat`。两次所得 45 个检查点和抽样记录逐字节相同。第 60 轮权重与抽样哈希在 `reference/rl-e25f/`。原地站立球距 RMS 从 F0 的 1.43、9.33、18.76 mm 降到三组均低于 1.7 mm。1 ms 正常步长下 F1、F2、F3 分别过 123、118、123 次，144 次均完赛，详见 `run/e25f-5emIB8rk/new-normal/`。下一步按两档步长复核多频响应、停车与不同高度站立。

## 2026-12-22 · E2.5-F 已复现基线，启动抗振对照

D250、200 Hz、第二轮 C 组。按上次交接复测 heading-1249001，37/48、48 场完赛，逐场成绩与归档一致。复采教师、验证及两轮纠错，120 个数组与原始哈希一致。新实验目录 `z=run/e25f-5emIB8rk`。按[抗振对照方案](../v4/V4-E25F.md)，F1 加历史力矩噪声，F2 惩罚多频扰动响应，F3 两者合并。三项输入及配比单测通过，实际训练命令为 `python rl/dagger_second.py --vibration --run "$z" --out "$z/models" > "$z/train.log" 2>&1`。下一步对照三颗种子的抽样顺序和闭环结果。尚未变更部署策略或启动 PPO。

## 2026-12-22 · E2.5-E 第二轮评估结束，暂不冻结

D250，200 Hz，三颗种子 1249001～1249003，开发 920100～920147，站立 920099。第一轮降权模型在 1 / 0.5 ms 下通过 122 / 121 次（每档 144 次）。第二轮 A 组合并数据为 118 / 118，B 组恢复小力矩训练权重为 118 / 120，C 组增加航向记忆为 121 / 121。C 组 288 次全部完赛，46 次失分均为速度 MAE 超过 0.10 m/s。正常步长 23 次失分中 22 次以欠速为主。左右单轮过槽最大横移均值从 0.891 m 降到 0.464 m。另断开 C 组航向输入，288 次中有 26 次提前终止。

正常步长下停车末秒球距 RMS 由第一轮 2.79 mm 升至 C 组 9.98 mm。第二、三颗模型在原地每 5 ms 反向出力，差动和横滚出现约 100 Hz 的振荡，三组都有。新站立工况 1290024～1290047 在每档每组均过 72/72，但稳球精度没有改善。下一步先分通道定位振荡，检查历史实发力矩与角速度的反馈，再看入障后跟速。未用公开及最终留出清单，未进入 PPO，默认控制器不变。

[完整报告](../v4/V4-E25E.md)与归档 `reference/rl-e25e/`。实测目录 `z=run/e25e-Szg2a3X9`。按 [tools/dagger-second.sh](../../../tools/dagger-second.sh) 分步运行采集、训练及两档 `rl/bc_eval.py`，汇总用 `python rl/eval_dagger.py --second --run "$z" --out "$z/evaluation" --jobs 24 > "$z/eval.log" 2>&1`，诊断用 `python rl/check_second.py --run "$z" --out "$z/controls" > "$z/controls.log" 2>&1`。保留 new-normal、new-half 失败轨迹和 controls/traces 站立轨迹。用 `bash tools/dagger-second.sh --train-only` 在新目录重做采集和训练，120 个数组及 45 个检查点一致。已清理两批共 13.07 GiB 可重建数组，完整脚本的评估段分步验证。原生 118/118、采样 127/127、接口自测和 Python 53/53 通过。

归档复测从下列命令开始，预期原地通过、37/48、48 场完赛。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/e25e-check-XXXXXXXX)
python rl/bc_eval.py --out "$z/normal" reference/rl-e25e/heading-1249001.npz > "$z/normal.log" 2>&1
~~~

## 2026-12-22 · E2.5-E 三组训练完成

D250，200 Hz，种子 1249001～1249003。原教师和两轮学生数据合并后每颗种子约 186～188 万拍。A 组均匀抽取（pool），B 组只调小力矩样本的训练权重（quiet），C 组在 B 上增加从复位起累计的偏航误差（heading）。A 组中停车小力矩样本的损失权重占 1.67%～1.89%，B、C 恢复到 5.01%。每颗种子三个模型的 36,706,080 次抽样顺序哈希一致。RTX 5080 上各模型更新 17,940 次，按第 60 轮保存，九份权重和抽样记录在 `reference/rl-e25e/`。复测了 E2.2 漏积分的兼容性。

实际命令为 `python rl/dagger_second.py --run "$z" --out "$z/models" > "$z/train.log" 2>&1`，沿用上一步目录。另从头复采重训到 `run/e25e-fuFNNfKY/`，45 个检查点和 training.tsv 逐字节一致。build 与 build-rl 构建成功，CTest 118/118、127/127，接口自测与 Python 53/53 通过。正常步长三组初测 118、118、121 次通过，均未超过第一轮 122 次。尚需汇总两档步长、抖动和分组误差。

## 2026-12-22 · E2.5-E 第二轮纠错数据已采集

D250，200 Hz，第一轮 284 维降权学生 1249001～1249003 分别独立驾驶，V2.1 recovery 只标注。先复测 E2.5-D，834 场的四张表完全一致。每颗学生使用相同的 192 场新道路（1280000～1280191）和 24 场持续站立（1290000～1290023），零速度指令持续 16 秒。道路完赛 180、182、182，站立完赛 24、24、19。第三颗学生站立时有 5 次碰框，立柱高度 720～750 mm。复跑五场评分完全一致，保留完整轨迹，全部失败照录。合计 2,004,200 个可靠纠错标签。此处只统计数据覆盖，完赛不代表通过。

输入和逐局摘要在 `reference/rl-e25e/`。实际目录 `z=run/e25e-Szg2a3X9`，先按上一条交接复测到 `$z/check`，复采原教师与第一轮纠错，18 个数组和 576 条记录同归档一致。再对 stand2、dagger2 分别运行 `python rl/dagger.py --split "$s" --out "$z/$s" > "$z/$s.log" 2>&1`。训练前可用下列命令在新目录核对站立，再复测道路。采集单测 2/2、Python 53/53。第二轮权重尚未训练。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
z=$(mktemp -d run/e25e-check-XXXXXXXX)
for s in stand2 dagger2; do
    python rl/dagger.py --split "$s" --out "$z/$s" > "$z/$s.log" 2>&1
done
~~~

## 2026-12-22 · E2.5-D 停车与过槽诊断已完成

D250，200 Hz、284 维，原版 BC、等权和降权模型各三颗种子 1249001～1249003。复测降权首颗种子站立通过、道路 41/48、完赛 45。两档步长共 198 次独立驾驶和 636 次诊断接管，834 条轨迹复跑哈希一致。19 次独立驾驶提前结束，所有接管均按失败记录。训练数据和默认控制器未变。

第一颗种子同向轮矩与俯仰在约 18 Hz 一起抖。第三颗差动与偏航在约 1.25 Hz 慢摆。正常步长的降权组 18 个停车窗口里，从 13 秒开始只接管差动，偏航 MAE 均值从 0.0258 降到 0.0015 rad/s，球距 RMS 从 2.79 降到 1.59 mm。12 次左右过槽从 5.6 秒只接管差动，最大横移均值从 0.891 降到 0.218 m。单独换横滚也能稳球，车身仍会摆。没有调整原验收门槛，单独站立偏航 MAE 门槛仍为 0.10 rad/s。

复采教师 1250000～1250191、纠错 1270000～1270191，原地 920099、开发 920100～920147。停车小力矩示范占比从 5.01% 降至 2.59%～2.71%。开发轨迹上从复位起累计偏航误差，停车和出槽时与较大教师差动的方向一致率分别为 94.5%、94.3%，降权第三颗种子出槽只有 64.9%。未证明加记忆能提高闭环成绩。

[实验报告与实际命令](../v4/V4-E25D.md)列出基线复测、分通道接管、训练池与开发集复核。逐局统计在 `reference/rl-e25d/`，现场日志和关键片段在 `run/e25d-PxD8lmzG/`，其中 `final/traces/` 保留站立、过槽及提前终止片段。build 与 build-rl 构建成功，CTest 118/118、127/127，补充历史方向测试后 StudentSampler 复测通过。Python 53/53，reference/smoke.cpp 通过。

下一步按 [V4 方案](../../V4-Plan.md)做第二轮纠错的配比对照，再单独验证航向记忆。本次只做诊断，未重训、未启用 PPO，也未使用公开清单或最终留出集。在 traybot 环境构建 build-rl 后，下一条复测命令预期得到 834 次运行和 912 个完整窗口。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/e25d-check-XXXXXXXX)
python rl/diagnose_dagger.py --out "$z/final" > "$z/final.log" 2>&1
~~~

## 2026-12-22 · E2.5-C 第一轮 DAgger 已完成，暂不冻结

D250，200 Hz，完整 284 维学生输入。三颗训练种子 1249001～1249003，各自在 1270000～1270191 上独立驾驶，V2.1 recovery 只标注。每个模型都用 17,940 次更新。开发种子 920100～920147，原地 920099。正常步长原版通过 43、33、32 场，等权组 42、39、42，末段降权组 41、40、41。降权组三颗种子两档步长都能站立，等权组第三颗在两档下偏航 MAE 都超出 0.10 rad/s。降权组在左右单轮过槽中仍有两次越界触地，配对停车窗口球距 RMS 从 1.28 升到 2.66 mm。尚未达到稳定替代原控制器的水平。

[结果与命令](../v4/V4-E25C.md)对应 `reference/rl-e25c/` 和 `run/e25c-8fiMfOCV/`。本次分步运行 `rl/shadow.py`、`rl/dagger.py`、`rl/train_dagger.py`、`rl/bc_eval.py`、`rl/eval_dagger.py`，按 [tools/dagger-first.sh](../../../tools/dagger-first.sh) 汇总了重做命令。新脚本已做语法检查，未从头再串跑一遍。576 局纠错样本重新采集一致，9 个新模型的 45 个检查点重训逐字节一致。保留 `new-normal/`、`new-half/` 与专家对照的失败轨迹，清理 8.29 GiB 可重建数组。原生 CTest 118/118、采样版 127/127、Python 53/53。未启动第二轮、PPO、公开清单和最终留出验收。

下一步先查起步前、停车、出弯时的差动轮矩与云台抖动，再安排新种子的第二轮纠错。在 traybot 环境构建 build-rl 后从下列复测开始，预期站立通过、道路 41/48，45 场完赛。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/e25c-check-XXXXXXXX)
python rl/bc_eval.py --out "$z/normal" reference/rl-e25c/taper-1249001.npz > "$z/normal.log" 2>&1
~~~

## 2026-12-22 · E2.5-B 已验证接管，下一步准备纠错训练

D250，200 Hz E2 学生，训练种子 1249001～1249003，开发种子 920100～920147 和站立 920099。三颗原版种子在两档积分步长下共 23 次提前终止。V2.1 recovery 以 200 Hz 提前约 1 秒接管，15 次能完赛。提前约 200 ms 只完成 4 次，这 4 次球距峰值都超出 100 mm。接管全部按学生失败处理，独立驾驶成绩不变。出槽后教师能纠正航向，不能消除已经积累的横移。

[报告和复现](../v4/V4-E25.md)记录了 50 条基线、248 个时点、496 次接管，包括另测的出弯和漂移权重。执行 `python rl/handover.py --out "$z/final"`，工作目录 `run/e25-w5fmh6BO/`，保留 `final/traces/` 失败片段，表格和权重在 `reference/rl-e25/`。复跑全部实验，原字段一致。接管功能加入后复测 A 的三个文件逐字节一致。接口自测、原生 CTest 118/118、采样版 127/127、Python 53/53 均通过。

本轮只做诊断。未启动 DAgger 训练、PPO、公开清单或独立留出验收。下一步在 traybot 环境构建 build-rl 后，用 [A 的命令](../v4/V4-E25.md#复测-a) 在新目录运行 `python rl/shadow.py --out "$z/alignment"`，核对归档，再按 [E2.5-C](../../V4-Plan.md) 生成新的训练工况。不得复用此次开发集轨迹训练。
