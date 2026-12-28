# V7.6 纯 PPO、平地与道路混合训练

[历次交接](README.md) · [当前进度](../../../STATUS.md)

## 2026-12-25 · 联合课程通过，冻结底盘

[联合课程报告与复现命令](../../V76-Joint.md)，[末批归档](../../../reference/rl-v76/pure/joint/)。D250 固定球，流 0，种子 1660000000，`d=run/v76joint-nuyN1mIK`。执行 `python -u rl/v76pure_train.py "$d/train" --joint`，9,750 批、59,904,000 拍、3,421.14 秒。无事后标定，按约定取末批 EMA。SHA256SUMS 通过，从归档复测 296 行道路、1,312 行平地和驾驶记录及汇总逐字节一致。联合课程与纯 PPO 34 项、工具 53 项通过。

依次为 1 ms / 0.5 ms。平地四种摆盘各 69/69，驻车 18/18、最差 3.51 / 3.48 mm，再起步 6/6、标准档 20/20，3 m/s 水平盘十车速度 MAE 0.01142 / 0.01140 m/s，满足 ≤0.020。水平道路 32/48，随动 31/48，均完赛 40 场，达到两种盘面各过 31 场、完赛 40 场的要求。1a 原有 29 场全保住。固定球 V2.1 水平盘仍多过 5 场。运动档 3/4，纵推 0/4，6° 上坡停车后 24 秒内最大位移 2.08 m。未用公开或盲测清单。

下一步用 `python rl/v76pure_road.py reference/rl-v76/pure/joint/ema.npy "$d/roads"` 在新目录复核冻结模型。底盘锁定，仅训练 2a 自由球托盘。当前通过的是固定球底盘测试，尚未验证自由球。

## 2026-12-25 · 同一机械构型的驻车偏差

第 7,000 批高速误差 0.01962 m/s，水平和随动道路各过 32 场，但驻车只过 6/18。执行 [875 mm 同车试验](../../V76-Joint.md#同一副车只改质量模式标记)，输出 `run/v76joint-nuyN1mIK/equal-probe.tsv`。两种立柱模式在这里的实际质量和尺寸相同，只切换模式时，理想锁存观测的共模轮速增量从 0.087 变为 0.357 rad/s，仿真位移从 5.70 变为 22.55 mm，半步长 5.99 和 22.50 mm。Pure 1a 同条件分别为 2.77 和 0.89 mm。联合与纯 PPO 34 项、工具 53 项通过。待末批用 `python rl/v76joint_park.py` 复核。

## 2026-12-25 · 联合训练中途的锐边复核准备

第 4,500、5,000、5,500 批的 1 ms 两种摆盘道路通过数都达到 31～32，完赛 40～41，驻车仍未过。为检查台阶 015 和沟槽 017 的改善是否只对特定接触时刻有效，按[相位复核](../../V76-Joint.md#锐边相位敏感性)运行 `python rl/v76joint_phase.py`。在 `run/v76joint-nuyN1mIK/phase-{a,mpc}.tsv` 中，三条锐边各十档偏移，1a 在 1 ms 原侧和换侧均 0/30，0.5 ms 各 1/30，V2.1 轮端四组均为 30/30。无偏移原侧和归档一致，工具 53 项通过。联合末批权重待训练结束后按同一命令检查，不纳入选模。

## 2026-12-25 · 联合训练第 1,000 批的驻车回退

运行目录 `run/v76joint-nuyN1mIK`。第 500、1,000 批水平盘的道路通过数分别为 34、30，完赛均为 39。五条原失分坡路入坡后 1.2～1.6 s 速度 MAE 均值 0.285、0.273 m/s，对照 1a 的 0.358。见 `train/batch-1000/development/events.tsv`。驻车从 12/18 降到 0/18，均完成 128 秒。第 1,000 批 18 种构型的静止轮速偏置全部为负，按局部斜率推算偏移 52～115 mm，锁存后实测 52～114 mm。已用前十组实际数据检查曝光和绘图、用旧对照复核逐场配对，工具 53 项通过。中间权重不参与选择，不校零。下一步等固定预算结束，按[末批复测命令](../../V76-Joint.md#末批复核与归档)完成双步长检查。

## 2026-12-25 · 联合课程的事件对齐检查

`run/v76joint-nuyN1mIK` 中执行[独立复测](../../V76-Joint.md#独立检查点复测)。1a 的 8 个事件时刻和长坡 80 个后段速度 MAE 与 `run/v76diag-8plqq3EP` 的独立诊断一致，开发道路水平和随动均通过 29/48、完赛 38/48。联合专项 4 项、工具 53 项通过。训练已从随机初始化启动，初始权重与 1a 的 initial.npy 一致。每 500 批运行 `python rl/v76joint_eval.py "$p/ema.npy" "$p/development"`，末批另外完整复测。当前不作放行结论。

## 2026-12-25 · 固定球底盘联合课程预检

D250，Pure 1a 随机初始化种子 1660000000，沿用其观测和奖励。[方案和命令](../../V76-Joint.md)。目录 `run/v76joint-nuyN1mIK`。先用 `python rl/v76pure_road.py reference/rl-v76/pure/road-res/ema.npy "$d/roads"` 对齐归档 296 行。正式课程全部 195 组场地构建成功。独立流 9 的 `--joint --smoke` 跑通 51 批和一次切换，初始概率比最大误差 4.77e-6，分组 KL 最大 0.004998 以内。联合与纯 PPO 单测 32 项、工具单测 53 项通过。下一步按文档运行 `python -u rl/v76pure_train.py "$d/train" --joint`，固定 9,750 批。末批闭环待测。

## 2026-12-25 · Pure 1b-Res 完成，暂停在固定球阶段

[报告与复现](../v76/V76-Pure-1b-Res.md)和[末批归档](../../../reference/rl-v76/pure/road-res/)。D250，种子 1661000000，流 0，`d=run/v76res-TRKQF2a7`。执行 `python -u rl/v76pure_train.py "$d/road" --road-from reference/rl-v76/pure/flat/ema.npy --residual`，3,250 批共 19,968,000 拍，1,419.82 秒。原生 124 项、V7.6 相关 9 项、纯 PPO 29 项和工具 53 项通过。

依次为 1 ms / 0.5 ms。末批 EMA 四种摆盘平地各 69/69、驻车 18/18，最大 2.80 / 2.52 mm，再起步 6/6、标准档 20/20。3 m/s 速度 MAE 0.03100 / 0.03095 m/s，未满足 ≤0.020。水平盘道路通过 29 / 29、完赛 39 / 40，随动盘通过 29 / 30、完赛 38 / 39，未满足各通过 ≥31、完赛 ≥40。纵推 0/4，运动档 3/4。驻车更新冲突解除，但匀速时残差与底座持续抵消，高速后期欠速。原 29 场保住，水平盘共同通过的平均速度误差从 0.01647 涨至 0.03425 m/s。保留 1a，未追加训练、校零或回选。未启动 2a，未用公开及盲测清单。

从归档复跑 296 行道路、1,312 行平地及驾驶记录逐字节一致。下次按报告设置环境变量，执行 `d=$(mktemp -d run/v76res-XXXXXXXX)` 和 `python rl/v76pure_road.py reference/rl-v76/pure/road-res/ema.npy "$d/roads" > "$d/roads.log" 2>&1`。

## 2026-12-25 · 固定球底盘同场对照

为区分底盘和稳球的影响，在训练之外补了同一固定球模型、同一水平盘或随动盘指令的 V2.1 轮端对照。用原 MPC + recovery 的左右轮请求，云台两路换用与 PPO 完全相同的摆盘与世界系伺服。不会用作教师、奖励或策略输入，也不代替 V2.1 自由球成绩。D250，开发种子 160000000～160000047，`d=run/v76res-TRKQF2a7`，执行 `python rl/v76res_eval.py "$d" --mpc --workers 6`，改用 4 线程另存复跑，`mpc-fixed.tsv` 共 192 行逐字节一致。先 1 ms 后 0.5 ms，水平盘通过 37 / 37，随动盘 36 / 35，均完赛 41/48。原生 124 项、V7.6 相关 9 项、纯 PPO 29 项和工具 53 项均通过。下一步等 1b-Res 末批按同一批种子做配对复核。

## 2026-12-25 · Pure 1b-Res 接口与开训前验证

按[独立残差试验](../../V76-Pure.md#1b-res冻结平地策略单独训练道路残差)，冻结 Pure 1a，零初始化末层。D250 固定球，`d=run/v76res-TRKQF2a7`。执行 `python rl/v76res_check.py "$d/probe"`，双步长 166,149 帧与 1a 一致，16 次动作探针均有运动响应。另用 `python rl/v76pure_road.py "$d/probe/ema.npy" "$d/zero-roads"` 对齐 1a 的 296 行道路记录。运行 `python rl/v76pure_train.py "$d/smoke" --road-from reference/rl-v76/pure/flat/ema.npy --residual --smoke`，独立流 9 通过 51 批短测。原生 124 项、RL 构建下 V7.6 相关 9 项、纯 PPO 29 项、Python 工具 53 项及接口自测均通过。正式运行删除 `--smoke`，改用 `"$d/road"`。

## 2026-12-25 · V7.6 Pure 1b-R 已完成，停止在固定球阶段

D250，种子 1661000000，流 0，`d=run/v76pure-r-WSiMaZqn`。执行 `python -u rl/v76pure_train.py "$d/road" --road-from reference/rl-v76/pure/flat/ema.npy --revised`。3,250 批含预热，共 19,968,000 拍，用时 1,018.57 秒，首次中断另计约 995 秒。前 3,133 批 40 个非计时字段、8 次权重和监控表完全复现。仅第 3,134 批改用双精度，概率比和 KL 均未放宽。

[复核报告](../v76/V76-Pure-1b-R.md)和[末批归档](../../../reference/rl-v76/pure/road-r/)。依次为 1 ms / 0.5 ms。EMA 四种摆盘平地各 69/69、标准档 20/20、再起步 6/6，3 m/s 十车速度 MAE 0.01902 / 0.01922 m/s，满足 ≤0.020。驻车仅 10/18、11/18，最大位移 24.82 / 23.42 mm，要求每车 <10 mm。静止时的零输出位置随构型偏移。水平盘通过 30 / 29，随动盘 29 / 30，均完赛 39/48，未满足每组通过 ≥31、完赛 ≥40。满转与相邻转向 960/960，运动档 3/4，飞智两种场地回放 2/2，纵推 0/4，12° 上坡没有一场在后 24 秒持续留在坡段。保留 1a 和原 1b。不回选、不加训，2a 因未放行未启动。未用公开及盲测清单。

从归档重跑的 296 行道路、1,312 行平地与驾驶逐场表都与首次末批复测逐字节一致。下次在 traybot 环境按[复现步骤](../v76/V76-Pure-1b-R.md#复现)设置环境变量，执行 `d=$(mktemp -d run/v76pure-r-XXXXXXXX)` 和 `python rl/v76pure_road.py reference/rl-v76/pure/road-r/ema.npy "$d/roads" > "$d/roads.log" 2>&1`。

## 2026-12-25 · 1b-R 概率比精度检查

第一次执行正式训练时，第 3,134 批在更新前停止。前 3,133 批计时 995.01 秒。异常现场在 `run/v76pure-r-WSiMaZqn/interrupted/error.{json,npz,pt}`。种子 1661000000，第 62 组第 46 路第 67 拍（从零计），共模原始均值 10.65418，标准差 0.01248。原生与 GPU 单精度前向相差 1.91e-6。整批 6,144 拍有一拍概率比偏差 0.000287，超过 0.0002。双精度复算最大偏差 0.000044。

有限偏差超限时，对该路整批重新用双精度计算前向、概率比、损失和 KL。行为分布仍取采样值。双精度仍超限或出现非有限值即停。用保存的批次与优化器重做诊断更新，接受 4 步，分组 KL 最大 0.00465 以内，未将诊断权重带入训练。执行 `python -m unittest -v rl/test_v76pure*.py` 和 `PYTHONPATH=tools python -m unittest discover -v -s tests -p '*.py'`，25 和 53 项通过，包括 CUDA Graph 前后切换、真实分布不一致和 NaN 拦截。

中断点缺少完整仿真和随机数状态。从同一 1a、同一种子重新执行 `python -u rl/v76pure_train.py "$d/road" --road-from reference/rl-v76/pure/flat/ema.npy --revised`，其中 `d=run/v76pure-r-WSiMaZqn`。需核对中断前各检查点、逐批记录和最终双步长成绩。

## 2026-12-25 · Pure 1b-R 预检

在 `run/v76pure-r-WSiMaZqn` 复现 1b 双步长道路，296 行与归档完全一致。按[复核计划](../../V76-Pure.md#1b-r一次固定预算的复核)执行 `python rl/v76pure_r_check.py "$d/probe"` 以及 `python rl/v76pure_train.py "$d/smoke" --road-from reference/rl-v76/pure/flat/ema.npy --smoke --revised`。流 9、种子 1651100000，前 50 批无物理终止，第 41～50 批各组 GAE 目标误差 RMS 为 2.52～4.42。最大起始概率比误差 2.20e-5 以内，上限 2e-4。第 51 批驻车 KL 0.00155。[原始检查表](../../../reference/rl-v76/pure/road-r-check/)。65 组场地均可构建，接口自测、124 项 CTest、24 项纯 PPO 测试、53 项工具测试通过。下一步用同一入口去掉 `--smoke`，输出到 `"$d/road"`。

## 2026-12-25 · V7.6 Pure 1b 结束，未放行自由球

D250 固定球，种子 1661000000，流 0。在 `run/v76pure-kwf82uIM` 按[复现命令](../v76/V76-Pure-1b.md#复现)跑满 3,250 批，含 50 批预热，共 19,968,000 拍、1,139.53 秒。[末批 EMA](../../../reference/rl-v76/pure/road/ema.npy) 在 1 ms 和 0.5 ms 下水平盘通过 30/48、完赛 39/48，随动盘通过 29/48、完赛 40/48。两种摆盘均要求通过至少 31、完赛至少 40。水平盘救回混合路 035，无新增道路失分。纵推 0/4，前 200 ms 扰动缩小，后 600 ms 恢复变差。

两档四种摆盘平地各 69/69、标准档 20/20、再起步 6/6，运动档 3/4。驻车 16/18，630 和 680 mm 等线密度构型超 10 mm。高速 MAE 0.03418/0.03433 m/s 超过 0.020。极限转向通过 960/960，坡停专项 160 场中只有 80 场在后 24 秒持续留在坡段，12° 上坡 0/40。保留 1a，未校零、未补训、未触碰公开和盲测清单。2a 因底盘未达标暂停。

下一次在 traybot 环境按报告设置路径，执行 `d=$(mktemp -d run/v76pure-XXXXXXXX)` 和 `python rl/v76pure_road.py reference/rl-v76/pure/road/ema.npy "$d/roads" > "$d/roads.log" 2>&1`，对照 [1b 道路汇总](../../../reference/rl-v76/pure/road/1b-roads.tsv)。

## 2026-12-25 · Pure 固定球道路对照

D250 1a 末批 EMA，`d=run/v76pure-kwf82uIM`。运行 `python rl/v76pure_road.py reference/rl-v76/pure/flat/ema.npy "$d/base"`，再用 `--mode extras` 单列转向和坡停。两步长水平和随动各 29/48，完赛 38/48，纵推 0/4。960 场满转与邻近转向通过。160 条 40 秒坡停中有 28 条在 16 秒前驶出坡面，另 4 条随后驶出，须单列。旧转向、道路专项和 53 项 Python 工具测试通过。

1b 训练第 500 批，1 ms，EMA 驻车从 18/18 降至 0/18，均跑满 128 秒，最大漂移 25.46 mm。过程结果在 `$d/road/batch-0500/monitor`。按原预算继续，末批复测同一清单。

## 2026-12-25 · Pure 1b 道路入口已验证

D250 固定球。按上次命令在 `run/v76pure-kwf82uIM` 复测 1a，双步长汇总逐字节相同。用 `python rl/v76pure_train.py "$d/smoke" --road-from reference/rl-v76/pure/flat/ema.npy --smoke` 验证[道路配置](../../V76-Pure.md#1b-固定球道路设置)。流 9，种子 1651100000。前 50 批底盘和探索幅度逐位不变，换场后第 51 批接受一次更新，锁存组 KL 为 0.00186，上限 0.005。[短测结果](../../../reference/rl-v76/pure/road-check/)。更新与采样测试 18 项、Python 工具测试 53 项均通过。接下来执行 `python -u rl/v76pure_train.py "$d/road" --road-from reference/rl-v76/pure/flat/ema.npy`。正式成绩待测。

## 2026-12-25 · V7.6 Pure 1a 通过，固定球平地

在 `run/v76pure-NpFzFqDa` 执行 `python -u rl/v76pure_train.py "$d/flat"` 和[双步长评测及归档命令](../v76/V76-Pure-1a.md#成本和复现)。D250，流 0，种子 1660000000，6,500 批共 39,936,000 拍，训练和过程检查 845.87 秒。按第 6,500 批 [EMA](../../../reference/rl-v76/pure/flat/ema.npy) 放行。两档四种摆盘各 69/69，驻车 18/18，最大净位移 2.80/2.52 mm，高速 MAE 0.01670/0.01670 m/s，再起步 6/6，标准档 20/20。运动档 3/4，90 秒录像末秒停车超限。旧 R 同入口对照每档救回 35 场，未新增失分。

训练中再起步任务未出现锁存后重启，关探索复测已覆盖。下一步 1b 保留有噪与无噪覆盖统计，先核对归档。按上文环境新建 `d=$(mktemp -d run/v76pure-XXXXXXXX)`，执行 `python rl/v76pure_eval.py reference/rl-v76/pure/flat "$d/flat-check" --full`，核对 [summary.tsv](../../../reference/rl-v76/pure/flat/summary.tsv)。未训练 1b 和自由球阶段，未触碰公开和盲测清单。

## 2026-12-25 · V7.6 Pure 1a 入口集成

D250 固定球。按[复测步骤](../v76/V76-Pure-Checks.md#复测)在 `run/v76pure-NpFzFqDa` 复现 check，四张表逐字节相同。运行 `python rl/v76pure_train.py "$d/integrated" --smoke`，流 9、种子 1650100000，51 批完成换场，驻车 KL 最大 0.00488，旧 R 高速 MAE 复现为 0.01460 m/s。[集成证据](../../../reference/rl-v76/pure/integration/)。更新循环 3 项、采样 15 项及 Python 53 项通过。下一步在相同环境独立执行 `python rl/v76pure_train.py "$d/flat"`，流 0、种子 1660000000，预算 6,500 批。长训成绩待测。

## 2026-12-24 · V7.6 Pure 1a 下次开工顺序

已写入[正式训练主循环约定](../../V76-Pure.md#正式训练主循环约定)。本次只更新文档。正式训练入口、跨批集成验证和 1a 长训尚未执行。

1. 在 `traybot` 环境按[复测步骤](../v76/V76-Pure-Checks.md#复测)新建输出目录，运行 `CUBLAS_WORKSPACE_CONFIG=:4096:8 python rl/v76pure_check.py "$d/check"`，核对[探索压力测试](../../../reference/rl-v76/pure/preflight/stress.tsv)与[单批更新](../../../reference/rl-v76/pure/preflight/step.tsv)。
2. 接入正式训练主循环，先短测第 50 到 51 批换场、分路停更、有限超限时的 Adam 恢复、非有限异常停机及原始权重与 EMA 复测。验证后单独提交。
3. 另建目录，从随机初始化启动 D250 固定球 1a，流 0，48 路 × 128 拍，共 6,500 批。第 1,501 批起满难度，每 500 批对照两套权重的 18 构型驻车、反相急停、高速跟踪与分组 KL，重点看第 2,500 至 4,500 批。

## 2026-12-24 · 纯 PPO 开训前修订完成，停在 1a 之前

D250，1a 从随机权重开始，今天未正式训练。下一步先在 traybot 环境按[复测命令](../v76/V76-Pure-Checks.md#复测)换空目录复现 `python rl/v76pure_check.py "$d/check"`，核对 [stress.tsv](../../../reference/rl-v76/pure/preflight/stress.tsv)。正式 1a 训练入口尚需接入这次自检用的标准差、分组 KL 与覆盖统计，按[方案](../../V76-Pure.md)用流 0，48 路 × 128 拍，6,500 批。不要直接运行旧 1a 脚本或加载 R 权重。手柄保留原始请求，跟踪奖励用因果整形参考。

课程流 9，执行 `python rl/v76pure_audit.py run/v76pure-TksO410h/final --cold-start`。2a 最低难度的 36 路扰动任务中，超出 0.4 m/s 的请求从 31 路降到 0，首发实际受推从 0 路升到 12 路。旧底盘和零输出托盘 240 路均在 16 秒内碰框，尚未验证学习后的稳球表现。[对照记录](../v76/V76-Pure-Checks.md#自由球起步课程)。四套满难度清单共 960 路未变。训练侧 15 项、Python 53 项和受影响的 PureCourseV76 复测通过。

## 2026-12-24 · 纯 PPO 自由球奖励与受推驻车

D250，旧 R 和零输出托盘只做轨迹回算。两档步长加速及正反推六局均碰框，检查到首次终止。新增窗口 RMS、向外滚速、35 mm 以上平滑峰值代价，受推保留回位目标。随机初始种子 1650100000，执行 `python rl/v76pure_check.py run/v76pure-TksO410h/ball`，五阶段单步预检通过。原生 CTest 124/124，训练版 156/156，训练侧 13 项、Python 53 项、接口自测通过。脚本和手柄回放 54 条与原表逐字节相同，未做实体手柄测试。[奖励与证据](../v76/V76-Pure-Checks.md#自由球奖励复核)。下一步检查 2a 最低难度。

## 2026-12-24 · 纯 PPO 驻车探索与更新复核

D250，随机初始权重种子 1650100000，课程流 9。在 traybot 环境按[复测命令](../v76/V76-Pure-Checks.md#复测)执行 `python rl/v76pure_check.py run/v76pure-TksO410h/base`，旧单批表逐字节相同。修订后换用 `run/v76pure-TksO410h/wheel`。再起步恢复驾驶探索，纯驻车和受推驻车轮端标准差下界 0.010。三档压力下最终最大 KL 0.00488，低于 0.005。[实测表](../../../reference/rl-v76/pure/preflight/stress.tsv)。训练侧 11 项和 Python 53 项通过。未正式训练。下一步核对自由球奖励和低速课程。

## 2026-12-24 · V7.6 纯 PPO 准备三　训练前自检完成

D250 双策略随机初始化，种子 1650100000，训练课程预检流 9。[检查报告](../v76/V76-Pure-Checks.md)及 [逐项数据](../../../reference/rl-v76/pure/check/)。旧 R 受推前已锁存，±0.45 N·s 推后 16 秒时 0/40 在原点 10 mm 内。冷启动 60 路驻车原噪声 0 路锁存，单独将驻车轮端探索缩至 1/16 后 49 路可锁存。托盘噪声不缩放。单批试更新并恢复，驻车 KL 最大 0.00349，底盘、托盘预警线分别为 0.005、0.01。冷启动联合批没有驾驶帧，未验证训练后的道路恢复。

在现有 traybot 环境执行 CUBLAS_WORKSPACE_CONFIG=:4096:8 PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python rl/v76pure_check.py run/v76pure-6zExE7XU/ready。复测换空目录。新增训练侧测试、Python 工具 53 项通过。未开始正式训练、未生成策略权重、未动默认控制器或公开与盲测清单。下一步若启动训练，按[纯 PPO 方案](../../V76-Pure.md)从 1a 随机初始化开始，先核查当期策略实际覆盖、锁存后回位和驻车分组 KL。

## 2026-12-24 · V7.6 纯 PPO 准备二　场地、实际采样和输入对齐

[实测记录和命令](../v76/V76-Pure-Checks.md)。D250 旧 R 原始网络仅作场地探针，航向记忆与偏航跟踪使用同一整形参考。流 9，训练清单不读取考试。双步长 54 条平地输入对照共 128,992 个完整策略窗逐项一致。新建五类训练场，固定球两个周期 307.2 万拍，自由球短测 24.576 万拍，临时水平盘未到达道路障碍。无新策略成绩。

在 run/v76pure-6zExE7XU 下执行 python rl/v76pure_audit.py "$d/course/checked"，补齐反相急停和光幕遮挡后执行 python rl/v76pure_audit.py "$d/course/gaps" --stages 1b 2a 2b。归档 reference/rl-v76/pure。原生及训练构建、CTest 124/124 和 156/156、Python 53 项、接口 smoke、机械设计 9 项及 77 组校核、SDL 虚拟手柄 4 项通过。未做真人实驾。下一步检查奖励、驻车和更新步幅。

## 2026-12-24 · V7.6 纯 PPO 准备一　确定训练与测试对应关系

[方案](../../V76-Pure.md)列出五类场地、每项考试对应的训练事件、预算与阶段放行建议。D250 原始 R 末批滑动平均复测命令为 python rl/v76s_final.py reference/rl-v76/r-flat/ema.npy run/v76pure-6zExE7XU/plan/R --flat。双步长反相摆盘 60/69、驻车 0/18、再起步 0/6。沿用原种子和物理，未启动训练。下一步生成独立场地和采样清单，核对实际事件。
