# V4 采样、行为克隆和观测消融

[历次交接](README.md) · [当前进度](../../../STATUS.md)

## 2026-12-22 · E2.5-A 影子教师通过对齐和无干预检查

D250，V2.1 recovery 与 E2 原版 bc200，训练种子 1249001。六局教师原轨迹重放中，19,200 拍的限幅标签与 E2 完全一致。学生在开发种子 920100～920147 和原地站立 920099 两档步长下共 98 局，挂载前后 2,343,114 个物理步的轨迹一致，成绩仍为 43/48 和 42/48。

[复测命令和记录](../v4/V4-E25.md)对应 `reference/rl-e25/` 和 `run/e25-w5fmh6BO/alignment/`。执行 `python rl/shadow.py --out "$z/alignment"`。接口自测、原生 CTest 118/118、采样版 127/127、Python 53/53 均通过。尚未用这些标签训练。下一步单独做接管诊断，检查教师在学生偏离后能否恢复。

## 2026-12-22 · E2.2 航向记忆未改善过槽，保留 E2 原版

D250，200 Hz，60 轮，含恢复段。训练种子 1249001～1249003，开发种子 920100～920147。只增加时间常数 2 秒、限幅 ±0.25 rad 的偏航误差漏积分。原评分不变，1 ms 步长从 108/144 降至 106/144，0.5 ms 从 106/144 降至 104/144。左右单轮过槽两档共 12 次均提前终止，第二颗种子还在左右 S 弯出弯时倾角越界。冻结网络后切断新增通道，过槽仍无完赛。

[实验与复测命令](../v4/V4-E22.md)对应 `reference/rl-e22/`。工作目录 `run/e21-Fr8thCk6/` 中，训练用 `rl/bc.py --hz 200 --recovery --heading --every 999`，失败片段在 `yaw/`、`yawhalf/`，路径在 `paths/`。36 个示范数组再次核验后已清理。原版权重两档步长 96 场复测完全一致。接口自测通过，原生 CTest 118/118、采样版 127/127、Python 53/53。DAgger、PPO、公开 352 场和新留出集尚未启动，先保留开发集与最终验收的隔离。

下一步按 [E2.5](../../V4-Plan.md)验证影子教师不干预驾驶，再采纠错示范。先在 `TrayBot-C/` 激活 traybot 并构建 build-rl，执行以下命令复核 43/48。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/e25-XXXXXXXX)
python rl/bc_eval.py --out "$z/check" reference/rl-e2/bc200.npz > "$z/check.log" 2>&1
~~~

## 2026-12-22 · E2.1 保留完整实发力矩输入

D250，200 Hz 纯 BC，60 轮。训练种子 1249001～1249003，开发种子 920100～920147。完整输入三次通过 43、33、32 场。只留轮矩平均值通过 27、29、23 场，原地末秒车速均值从 0.0118 降至 0.0048 m/s，碰框却从 3 次增至 30 次。250 Hz 去掉力矩可减轻长训练后的漂移，整体成绩仍低于 200 Hz。站立和道路评分沿用 E2。

[实验与复测命令](../v4/V4-E21.md)覆盖 48 个模型和 2304 场，归档在 `reference/rl-e21/`。工作目录 `run/e21-Fr8thCk6/`，失败片段在 `failures/`。原版 576 场复测、bc200 重训和示范数组校验一致。原生 CTest 118/118、采样版 126/126、Python 53/53。未开始 DAgger、PPO 或最终验收。下一步沿用下方 E2 的半步长命令核对左轮过槽，再单测航向记忆。

## 2026-12-22 · E2 完成，冻结 200 Hz 纯行为克隆基线

[实验报告和复测说明](../v4/V4-E2.md)记录了全部 19 个候选。在 D250、轮端各 8 N·m、云台各 4 N·m 上，学生每 5 ms 独立输出四路力矩。入选 `reference/rl-e2/bc200.npz` 用种子 1249001 和 611,768 个可靠标签训练 60 轮，含恢复段，四轴等权。250 Hz 对照权重为 `bc250.npz`。最后补测的三组云台损失加倍分别过 41、39、28 场，平均通过数与等权相同，提前终止合计多 1 场。

开发种子 920100～920147。正常步长 1 ms 学生 43/48、同频教师 44/48、原生教师 45/48。学生全程完赛，平均球距 RMS 5.213 mm，五场速度 MAE >0.10 m/s。0.5 ms 积分时学生 42/48，`local/07` 左轮过槽后最大横移 1.395 m，11.144 秒左轮中心越界，11.557 秒触地。不同训练种子成绩波动，不能据此宣称泛化通过。未运行 DAgger、PPO、公开 352 场或最终留出测试。

两份归档权重在两档步长的 192 场复测评分一致，30 个学生抖动窗口可复现。36 个示范数组重新生成并按字节核对，200 Hz 权重复训一致。原生 CTest 118/118、采样版 126/126、Python 53/53。记录在 `run/e2-NHjm4C32/`，失败轨迹在 `final-normal/` 和 `final-half/`。已清理可复现的逐拍示范数组，重建命令见报告。

下次在 `TrayBot-C/` 激活 `traybot`，构建 `build-rl` 后执行下列命令。下一步按 [E2.5 方案](../../V4-Plan.md)验证影子教师不干预驾驶，再做纠错示范，优先检查过障后的航向与横移。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/e2-XXXXXXXX)
python rl/bc_eval.py --trace --out "$z/normal" reference/rl-e2/bc200.npz > "$z/normal.log" 2>&1
python rl/bc_eval.py --trace --half --out "$z/half" reference/rl-e2/bc200.npz > "$z/half.log" 2>&1
python rl/jitter.py --student reference/rl-e2/bc200.npz --out "$z/jitter" > "$z/jitter.log" 2>&1
cmp reference/rl-e2/jitter.tsv "$z/jitter/jitter.tsv"
~~~

## 2026-12-22 · E2 纯 BC 训练与选频

D250、两层 128 单元，CUDA 上使用 Smooth L1（β=0.05）、Adam、批次 2048。训练 60 轮的 200 Hz 短历史组通过 9/48，加 EMA 后 35/48，再加入正常恢复段后 43/48。250 Hz 分别为 28、38 和 16 场。加入恢复段后换三个网络种子 1249001～1249003，200 Hz 分别过 43、33、32 场，250 Hz 过 16、35、34 场。首轮差距未稳定重现。把 250 Hz 延长到 100 轮、200 Hz 延长到 125 轮，累计样本数接近，两组成绩反而下降。全部 16 个模型的[结果](../../../reference/rl-e2/summary.tsv)、曲线和逐场表均保留。

保留 200 Hz 的 `rec200` 为纯 BC 基线，另存 250 Hz 的 `base250` 作对照。原始命令为 `python rl/bc.py --data "$z/demos" --out "$z/rec200" --hz 200 --recovery`，`z=run/e2-NHjm4C32`。下一步从归档权重复测、保留关键失分轨迹，按相同窗口复核抖动和积分步长。尚未运行 DAgger 或 PPO。

## 2026-12-22 · E2 教师示范

在 `run/e2-NHjm4C32/` 复核 E1，接口测试和 30 个抖动窗口一致，200/250 Hz 每批中位数 1.561/1.568 秒。首次示范回放物理状态一致但学生输入有 4.97% 的元素不同。查到学生未开启自适应姿态和速度估计，已统一两条学生路径的估计器，独立驾驶仍不构造教师。重新跑原速、250 和 200 Hz，6 场共 91,200 次决策的输入、标签、实发和后继状态全部对齐。原生 CTest 118/118、采样版 126/126、Python 53/53。

在 `traybot` 环境用上一节相同的环境变量，在新目录依次运行 `python rl/bc_data.py --pilot --out "$z/pilot2"` 和 `python rl/bc_data.py --out "$z/demos"`。训练 192 场、独立验证 24 场，均为 D250，按整局分开。V2.1 限幅后保持在两档的训练集分别过 178 和 177 场，验证集均过 23 场。清单与核对结果见 [rl-e2](../../../reference/rl-e2/)。下一步训练纯 BC，关闭教师做独立驾驶评估。

## 2026-12-22 · E1 完成，E2 优先试 250 Hz

[独立推理与计时报告](../v4/V4-E1.md)和[逐批数据](../../../reference/rl-e1/)已归档。D250 的 24 条计时轨迹（940100～940123）每批推进 384 仿真秒。8 轮交替测量，200 Hz 用 1.529 秒，250 Hz 用 1.552 秒，中位数差 1.49%，低于 15% 参考线。250 Hz 单次推理 P99 为 6.01 µs，含全部历史更新的周期累计 P99 为 8.92 µs。

计时回放使用教师请求驱动仿真，学生计算动作，GPU 用合成目标更新一次整批，不保留权重。另做的独立零输出对照每档 24 场都碰框，逐场终止时刻和评分相同。E2 尚未训练，不能据此判断控制优劣。V2.1 的 30 个抖动窗口已归档。原生 CTest 118/118、采样版 126/126、Python 工具 53/53 通过。

本次目录为 `run/e1-13HhtUHh/`。在 `traybot` 环境构建后，按以下命令从新目录复测。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/e1-XXXXXXXX)
ctest --test-dir build-rl -R Student --output-on-failure > "$z/student.log" 2>&1
python rl/jitter.py --out "$z/jitter" > "$z/jitter.log" 2>&1
cmp reference/rl-e1/jitter.tsv "$z/jitter/jitter.tsv"
python rl/benchmark_student.py --jobs 24 --repeats 8 --out "$z/final" > "$z/final.log" 2>&1
~~~

下一步按 [E2 方案](../../V4-Plan.md)抽新训练种子，先验证观测与限幅后、滞后前的教师标签对齐，再小规模对照 250 和 200 Hz。计时组、开发组、公开和留出清单均不参与训练。

## 2026-12-22 · E1 独立学生接口

学生使用 284 维输入、两层各 128 单元，直接输出四路力矩。历史覆盖 20 ms，另可启用 50/300 ms EMA。推理路径没有教师、地形真值和 Critic 输入。运行 `ctest --test-dir build-rl -R Student --output-on-failure` 可复核时钟、光幕缺测、镜像、保持、复位、步长减半、回放和分配。测试最初遗漏模拟时钟，分配测试还错误地加载了粗糙路，改用 1 ms 时钟和完整的平地转弯记录后通过。200、250、500 Hz 每档预热后连续回放 16,000 拍，推理零堆分配。原生 CTest 118/118、采样版 126/126、工具测试 53/53。

用种子 940000 的随机网络在 D250 两个工况（940001、940002）检查三档频率和两种记忆配置。2,124 个决策的 C++ 与 PyTorch 归一化动作最大绝对差为 1.20e-7 以内，门槛 2e-5。随机学生在 0.505～0.658 s 倾角越界，不能按提前退出的整局时间比较吞吐。记录在 `run/e1-13HhtUHh/agreement.json`。下一步用固定时长实测成本，另存教师抖动基线。

## 2026-12-22 · E1 光幕分轴校正

从 `bc31d86` 复跑下方 E0 命令，逐场表、半步长、站立和轨迹摘要与存档一致。观测接口升至第 2 版，增加 X、Y 最近一次有效校正的采样时刻、到达时刻和当时位置，旧字段保留。单轴失效、过期、重复、乱序、恢复和复位测试通过。重新构建两套程序后，原生 CTest 118/118、采样器相关测试 6/6、接口自测通过。运行 `PYTHONPATH=build-rl:rl python -c 'import e0,sys; e0.verify(e0.load_plan(),24,e0.Path(sys.argv[1]))' run/e1-13HhtUHh/axis`（先建空目录），D250 的 48 场、768,000 拍仍与 E0 摘要完全一致。记录在 `run/e1-13HhtUHh/`。下一步验证学生独立推理。

## 2026-12-22 · V4 E0 力矩保持

**E0 已完成。E1 首选 200 Hz 四路直接力矩，短测 250 Hz，保留 500 Hz 对照。** [选频依据和复测方法](../v4/V4-E0.md)已归档。默认驾驶配置未变。

D250、轮端各 8 N·m、云台各 4 N·m，`mpc21 + recovery`，开发种子 920100～920147，站立另用 920099。500 Hz 原始请求保持和原生 V2.1 共 768,000 个电机拍逐拍一致，独立命令行评分也相符。积分步长 1 ms、从 0 ms 开始时，原生通过 45/48，限幅后保持 500、250、200、100 Hz 依次通过 45、42、44、43 场。全部完赛，平地均为 12/12。200 Hz 混合路平均球距 RMS 为 4.596 mm，原生为 4.675 mm。新增失分 `mixed/11` 的速度 MAE 为 0.1022 m/s，门槛为 0.10 m/s。

换起始时刻，250 Hz 通过 42～45 场，200 Hz 通过 42～44 场。步长减半后原生也在 `mixed/11` 超线，200 Hz 比同期原生多丢 `disturb/02`。不能凭一场之差锁定训练频率。E0 仅计教师采样耗时，学生接口、GPU 更新、示范和 PPO 尚未开始。

源码基于 `5aa259d` 加本次工作区改动。清单、轨迹摘要、逐场成绩和独立计时在 [reference/rl-e0/](../../../reference/rl-e0/)，本机日志和失败片段在 `run/e0-ilWzRvWT/`。完整重跑与首轮的清单、轨迹摘要、逐场表、半步长表、站立结果按字节一致。原生 CTest 117/117、带采样模块 CTest 121/121、Python 工具测试 53/53 和 `reference/smoke.cpp` 均通过。

下次先在 `TrayBot-C/` 激活 `traybot`、按 [E0 说明](../v4/V4-E0.md#复测)构建，再用以下命令复现。核对后从 [E1](../../V4-Plan.md) 的光幕分轴时间戳、可用观测和独立推理开始。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/e0-XXXXXXXX)
python rl/e0.py --jobs 24 --phases --half --out "$z/recheck" > "$z/recheck.log" 2>&1
cmp reference/rl-e0/identity.json "$z/recheck/identity.json"
cmp reference/rl-e0/cases.tsv "$z/recheck/cases.tsv"
cmp reference/rl-e0/half.tsv "$z/recheck/half/cases.tsv"
~~~

## 2026-12-21 · V4 方案评审

已整理 [V4 实验方案](../../V4-Plan.md)。接续顺序有一处调整，先做 E0 力矩保持对照，再采集示范。200 Hz 决策与 500 Hz 内环的采样时刻会交替错开，限幅后保持也可能改变高速轮端可用力矩，因此先分开验证这两个影响。此次只整理文档，E0～E6 均未执行，没有新训练结果或选定的频率。

下次在 `TrayBot-C/` 运行 `python3 tools/course_compare.py reference/course-v1/mpc21.tsv reference/rl-v3d/gate.tsv`，核对挑战组 134 对 137。然后固定开发清单，以 D250、单轮 8 N·m、`mpc21 + recovery` 为基线，验证 500 Hz 保持原始请求逐拍等价，再比较四档频率和两种保持方式。
