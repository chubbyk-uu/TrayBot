# V7.6 自由球、行驶与驻车组合验收、数据去重

[历次交接](README.md) · [当前进度](../../../STATUS.md)

## 2026-12-26 · 开发机实验数据去重

项目占用从 9.12 GiB 降至 7.89 GiB。移除 3,611 份重复轨迹和遥测、1,869 份已有正式归档的副本和 26 份重复工具。另将 9 份旧遥测压为同目录的 `telemetry.csv.zst`。清理后按原文件 SHA-256 核对全部 5,515 项，并在临时目录试恢复。手柄实录等六份历史压缩包、`reference/` 和最近一次 V7.6 验收目录校验一致。

清单与恢复工具仅存于本机。进入 TrayBot-C 并使用 traybot 环境，执行 `z=run/cleanup-ifbWpWTM` 和 `python "$z/restore.py" --check` 可复核。要恢复单个文件，将 `--check` 换成 `$z/plan.tsv` 的第二列原路径。后续清理请保留第三列所指的源文件。

## 2026-12-26 · V7.6 行驶与驻车组合验收完成

[验收结论](../../V76-Accept.md)与[逐场数据](../../../reference/rl-v76/pure/accept/)。D250，Joint 底盘种子 1660000000，2a 行驶和 Split 驻车均为 1662000000、流 0。冻结单种子，未调参或回选。两档步长平地 69/69、站立 24/24、标准档 20/20、驻车 18/18，最差净位移 3.74 mm、末 24 秒俯仰 0.109°，门槛 10 mm、0.20°。驾驶场飞智回放完赛但球距峰值 149.47 / 160.36 mm，运动档 0/4。CPU 0 决策拍完整控制 P99 为 40.08 µs。未测实体手柄、异步桌面负载或多训练种子。

新盲测 1986000001～1986000240 已一次跑完，常规 96/104、挑战 62/104、边界 9/32。挑战比 2a 多过 1 场，比 V2.1 少过 24 场，39 场完赛失分中有 36 场速度超限，上下坡分别慢 0.169、快 0.141 m/s。该清单已揭晓，勿重用做独立验收。保留组合供比较，未更改默认控制器。

在 `d=run/v76-accept-XIselQ4W` 下依次完成 `python rl/v76_exam.py "$d" blind`、`python rl/v76_drive_exam.py "$d"`、`python rl/v76_review.py "$d" blind manual`、`python rl/v76_exam.py "$d" timing`、`python rl/v76_review.py "$d" verify`。复核 3,880 条同场评分、352 局驾驶与 386 条开发记录。归档校验通过，保留输入、日志、逐局结果与失败片段，移除本次临时逐帧数组 11.13 GiB。工具测试 53 项及自由球与双分支测试 8 项通过。下次从 `PYTHONPATH=build-rl:rl:tools python rl/v76_accept.py check reference/rl-v76/pure/accept/freeze` 开始，已在归档目录复核 468 场一致。

## 2026-12-26 · V7.6 组合公开与专项复测

`d=run/v76-accept-XIselQ4W`。D250 原门槛，同场运行 `python rl/v76_exam.py "$d" public special half`，再用 `python rl/v76_review.py "$d" public special half` 复核。原生 MPC 的公开表逐字节匹配。候选常规 145/156、挑战 96/156、边界 10/40。挑战上下坡均未过，速度均差分别为 −0.157 和 +0.131 m/s。M3 30/30，M4 200/200，急停与 S 弯全过。91 场半步长有 6 场转过、1 场转失，标准混合路两档均 8/16。9 份压缩逐场表与原数据一致，见 [验收报告](../../V76-Accept.md)。已按冻结配置启动 240 场留出与驾驶检查，切勿重复运行盲测。下一步在独占 CPU 0 时运行 `python rl/v76_exam.py "$d" timing`。

## 2026-12-26 · 冻结 V7.6 行驶与驻车组合，完成原生入口预检

D250，主候选为 2a 行驶与 Split 驻车，底盘保持 Joint 末批。模型与清单见 [冻结记录](../../../reference/rl-v76/pure/accept/freeze/seal.json)，[验收约定](../../V76-Accept.md)。`d=run/v76-accept-XIselQ4W`，`python rl/v76_accept.py freeze "$d/freeze"` 生成新留出 104 / 104 / 32 场，种子 1986000001～1986000240。旧扫描器不支持列表型训练配置，改为递归扫描，并核对速度与镜像。未用新样本调参。

`python rl/v76_accept.py check "$d/freeze"` 通过，2a 和 Split 各 117 场双步长共 468 场与原始开发评分一致。原生 CTest 124 项、build-rl 的 V7 相关测试 16 项、接口自测、工具 53 项与 Split 3 项通过。公开组开始复测，下一步核对 `$d/public/mpc21.tsv` 与原表，盲测尚未执行。

## 2026-12-26 · Pure 2a-Split 双分支自由球托盘通过全项平地与驻车门槛，V7.6 收口

**双步长通过平地 69/69、站立 24/24、标准档 20/20、再起步 6/6、18 构型 128 秒驻车 18/18，开发道路保持 31/48（完赛 41/48）。** [完整报告](../../V76-Tray-Split.md) · [末批归档](../../../reference/rl-v76/pure/tray-split/)。D250，1 ms / 0.5 ms，末批 EMA 关闭探索，无事后校零或检查点回选。18 构型驻车最差净位移 3.78 / 3.74 mm，最差俯仰 0.1083° / 0.1083°（门槛 <0.20°），主车 830 mm 俯仰 0.0897° / 0.0898°、横滚 0.1154° / 0.1153°。开发道路逐场与 2a 相同（31/48），固定 30 场球距 RMS 均值 13.55 / 13.54 mm（高于 2a 的 9.20 mm，低于 30 mm 门槛），速度 MAE 0.01801 / 0.01820 m/s。运动档 0/4，飞智平地通过、驾驶场完赛但球距超限，未做实体手柄实驾、多种子、公开 352 场及盲测。

目录 `run/v76-split-20261226`。冻结 `reference/rl-v76/pure/joint/ema.npy`，轮端零探索。托盘拆为按因果锁存位 `x[199] > 0.5` 精确路由的两个独立镜像 MLP（`drive` / `park`），各自独立优化器、可学习 `std`（无强压上界）与 `<=0.01` KL 护栏，共享完整轨迹 GAE 与 Critic，沿用 2a 纯平地配额与原奖励（仅升格每组 2 条驻车为 128 s / 64 s 静停）。流 9 51 批短测最大起始概率比误差 1.91e-6。正式种子 1662000000、流 0 运行 `python -u rl/v76split_train.py run/v76-split-20261226/train`，3,600 批共 22,118,400 拍，耗时 762.46 s，`drive` / `park` 分别接受 35,133 / 37,134 步，均零拒绝。

`build-rl` V76 CTest 9/9、训练单测 54/54（含 `rl/test_v76split.py` 3 项）、工具单测 53/53 通过。归档 SHA-256 校验通过，独立进程重跑 `python rl/v76free_eval.py "$d/replay" --source reference/rl-v76/pure/tray-split` 共 772 行评分与 `scores.tsv.gz` 逐字节一致。V7.6 纯 PPO 实验到此收口，保留 `2a` 作动态对照，不改默认控制器。

## 2026-12-26 · Pure 2-Joint 单阶段托盘训练收口

**保留原版 2a 作动态对照，停止本轮训练。** [完整报告](../v76/V76-Tray-Joint.md)。D250，1 ms / 0.5 ms，末批 EMA 的驻车从 5/18 提到 15/18，最差位移 2.91 / 3.04 mm，三种构型俯仰仍超过 0.20°。平地 51/69，站立 24/24，标准档 20/20。开发道路完赛均为 41/48，通过 25 / 24 场，未达到 31 场。固定 30 场球距 RMS 均值 23.52 / 23.50 mm，超过 10 mm 目标。1 ms 起步段合并球距 RMS 从 11.29 升到 46.51 mm，同一份 2a 输入下新策略给的起步托盘前倾角较小，未见云台力矩饱和。

`d=run/v76-tray-joint-3rzai5Q5`，`p=reference/rl-v76/pure`，运行 `python -u rl/v76pure_train.py "$d/mixed" --tray-from "$p/joint/ema.npy" --tray-joint`。种子 1662000000，流 0，场景从 1700000000 起。冻结底盘，轮端零探索，托盘从零训练 4,900 批共 30,105,600 拍，耗时 2,097.96 秒。权重、训练曲线与失败记录在 `reference/rl-v76/pure/tray-mixed/`，同场与同输入诊断在 `reference/rl-v76/pure/mixed-results/`。两份归档校验通过，复跑 772 行评分逐字节一致。仅清理本轮有相同副本的 257 份轨迹，约 54 MiB。

原生 CTest 124 项、build-rl 的 V76 测试 9 项、训练相关 Python 测试 51 项和工具测试 53 项通过。按计划未扩种子、未上公开清单和独立盲测，飞智仅做指令回放。复测按报告设置环境，运行 `out=$(mktemp -d run/v76-mixed-XXXXXXXX) && python rl/v76free_eval.py "$out/replay" --source reference/rl-v76/pure/tray-mixed > "$out/replay.log" 2>&1`。

## 2026-12-26 · 核对 2-Joint 检查点与覆盖统计

D250，`d=run/v76-tray-joint-3rzai5Q5`，种子 1662000000。原版 2a 初始随机权重匹配。正式训练第 500 批，1 ms 中途关探索，18 种驻车通过，3 m/s M3 为 0/10，急停已完赛但峰值 162.06 mm。最近 250 批平均接受 5.90 步，未整步拒绝。按原配方继续到 4,900 批。

`python -m unittest -v rl/test_v76joint.py rl/test_v76pure*.py rl/test_v76tray*.py rl/test_v76free.py` 51 项、工具 53 项、build-rl 的 V76 测试 9 项通过。验证旧 2b 的归档汇总、窗口与课程统计不变。V7.5-F 双步长 96 行已核对。下一步末批运行 `python rl/v76free_eval.py "$d/mixed-final" --source "$d/mixed/batch-4900"`。

## 2026-12-26 · 2-Joint 入口和独立流短测通过

D250，`d=run/v76-tray-joint-3rzai5Q5`。[复现与预算](../v76/V76-Tray-Joint.md)。原生 CTest 124 项、接口自测、训练 50 项、工具 53 项通过。独立种子 1652100000、流 9，`--tray-joint --smoke` 首 51 批平均接受 11.71 步，11 批减半，0 次整步拒绝，起始概率比误差 1.91e-6，接受 KL 小于 0.01。底盘逐拍无探索并核对托盘前馈。下一步 `python -u rl/v76pure_train.py "$d/mixed" --tray-from "$p/joint/ema.npy" --tray-joint` 跑唯一正式种子 1662000000。

## 2026-12-26 · Pure 2-Joint 固定条件与基线
按[单阶段方案](../v76/V76-Tray-Joint.md)追加一轮独立托盘训练。D250，`d=run/v76-tray-joint-3rzai5Q5`，`p=reference/rl-v76/pure`。已校验 2a 的 SHA 并运行 `python rl/v76free_eval.py "$d/base" --source "$p/tray-flat"`，双步长原始及 EMA 共 772 行与归档完全一致。平地 69/69、道路 31/48、驻车 5/18。下一步用 51 批独立流核对倍率、动作回放与 KL 后启动 4,900 批，不回选。

## 2026-12-26 · V7.6 纯 PPO 自由球收口，保留 2a 作动态对照

[结果与完整命令](../v76/V76-Free.md) · [同场表](../../../reference/rl-v76/pure/free-results/) · [冻结组](../../../reference/rl-v76/pure/tray-frozen/) · [联合组](../../../reference/rl-v76/pure/tray-joint/)。D250，8/4 N·m，1 ms / 0.5 ms，`d=run/v76-road-tray-D2DvE3Ua`，`p=reference/rl-v76/pure`。在 2b 末批基础上运行 `python -u rl/v76free_train.py "$d/frozen" --branch frozen` 和同样的 joint 组。种子 1664000000，流 0，每组 2,450 批，含 50 批价值预热。并行训练各耗 1,240.47、1,340.17 秒。按末批 EMA 关探索复测，不做事后校零或检查点回选。

- V2.1 开发道路 36/48。2a、2b 均 31/48。固定 30 场主步长球距 RMS 依次为 3.38、9.20、10.85 mm。2a 的驻车仍为 5/18。
- A 道路 32 / 31，唯一净增的混合路 035 在半步长速度 MAE 为 0.100038 m/s。平地 60/69，驻车 14/18，站立抗扰 0/24，全部站满但球距 RMS 超 10 mm。B 道路 30 / 30，丢沟槽 005，平地 64/69，站立抗扰 24/24，驻车 0/18，全部净位移超 10 mm。两组都完赛 41/48、标准档 20/20，运动档 0/4 和 1/4。3 m/s 急停主步长球距峰值 124.59、111.70 mm。
- 两次独立加载各 772 行评分逐字节一致，核对完整课程、预热、哈希及训练 48 项、工具 53 项单测。仅清理逐字节相同的 552 个临时 npz，释放 161 MiB。下一次复核先按文档设置新目录，运行 `python rl/v76free_eval.py "$d/joint-replay" --source "$p/tray-joint" --joint`。
- 本轮到此结束。单种子未通过全部要求，不更新默认控制器，不追加训练、公开 352 场或新盲测。手柄结果来自实录回放，本轮未做实体实驾。

## 2026-12-26 · Pure 3 中途制动退步

D250，同一正式训练的第 1,000 批，1 ms 关闭探索。[逐场与轨迹](../../../reference/rl-v76/pure/free-mid/)，[复现与回算](../v76/V76-Free.md)。A 冻结、B 联合分别通过平地 56/69、60/69，失分都涉及球距峰值。3 m/s 急停峰值 145.55 / 129.52 mm，2b 为 87.15 mm。相同 2a 输入下制动倾角幅值减小。回算原奖励确认制动段有扣分，原分段轨迹和同输入表逐字节不变。训练 48 项与工具 53 项单测通过。

不改训练，不按中途结果换权重。下一条复现命令为 `python rl/v76free_eval.py "$d/frozen-final" --source "$d/frozen/batch-2450"`，联合另带 `--joint`。

## 2026-12-26 · Pure 3 分支一致性与 2b 逐场差距

D250，`d=run/v76-road-tray-D2DvE3Ua`。种子 1664000000、流 0，按[等预算分支](../v76/V76-Free.md)启动 frozen 和 joint。前 50 批分组价值误差、第 1 与第 51 批采样哈希完全一致。加入归档前配置与权重校验、两组完整课程核对及固定球诊断列。短测文件交换检验能拒绝采样哈希或预热记录差异。复验 2b 归档 772 行，训练 48 项和工具 53 项单测通过。

`python rl/v76free_compare.py "$p/free-mpc.tsv" "$d/compare-test" 2a=$p/tray-flat 2a-R=$p/tray-flat-r 2b=$p/tray-road` 核对双步长。V2.1 与 2b 都跑完相同的 41 场。五场差距里四场在速度，一场在球距峰值。三场速度误差在固定球时就已超限。两组训练中，下一步 `python rl/v76free_eval.py "$d/joint-final" --source "$d/joint/batch-2450" --joint`，冻结组不带 `--joint`。

## 2026-12-26 · Pure 3 对照入口与配对短测

D250，`d=run/v76-road-tray-D2DvE3Ua`。按 [复现命令](../v76/V76-Free.md) 运行 `python -u rl/v76free_train.py "$d/pair-joint" --branch joint --smoke` 及 frozen 组。短测种子 1654100000、流 9。两组初始权重、采样第 1 和 51 批、解冻首步后的托盘 EMA 完全相同。联合组起始概率比最大误差 0.000120，小于 0.0002，5 个入口单测通过。下一步用 `python -u rl/v76free_train.py "$d/frozen" --branch frozen` 和 joint 组各 2,450 批，按末批关闭探索双步长复测。正式成绩待测。

## 2026-12-26 · Pure 2b 双步长 31/48，制动精度下降

[结果与复现](../v76/V76-Free.md) · [归档](../../../reference/rl-v76/pure/tray-road/)。D250，`d=run/v76-road-tray-D2DvE3Ua`，种子 1663000000，`python -u rl/v76free_train.py "$d/road"` 实跑 1,700 批，612.79 秒。运行报告所列原生双步长、分段回算、同输入诊断、归档和复测，训练单测 47 项、工具 53 项、SHA-256 及独立进程复跑 772 行一致。

两档均平地 69/69、标准档 20/20、站立 24/24、运动档 0/4。驻车 4/18，830 mm 俯仰 0.367° / 0.368°，超出 0.20°。道路与 2a 逐场通过和完赛相同，31/48、41/48。固定 30 场球距 RMS 从 9.20 / 9.18 涨至 10.85 / 10.83 mm，增量集中于制动。2b 不替代 2a。下一步按同起点等预算做冻结与联合训练对照。未做额外种子、公开、盲测或实驾。复现用 `python rl/v76free_eval.py "$d/check" --source reference/rl-v76/pure/tray-road`。

## 2026-12-26 · 复核自由球同场评分

D250，两档步长，`d=run/v76-road-tray-D2DvE3Ua`。[复现命令](../v76/V76-Free.md#同场对照)。执行 `python rl/v76free_eval.py "$d/mpc.tsv" --mpc --workers 6` 重跑 V2.1，234 场与前次同场记录一致。V7.5-F 的 96 场原生复跑通过，原版 2a 对 F 配对表逐字节一致。用新评测入口复跑原版 1 ms 的 193 场，与原评分一致。12 项相关测试、53 项工具测试通过，增加底盘配对防错后专项 4 项通过。

2b 第 500 批只做过程检查，平地 69/69、道路 30/48、驻车 4/18，未回选。下一步等末批 1,700，复测两档并保留第一处退步。

## 2026-12-26 · Pure 2b 续训接口和短测通过

[方案和命令](../v76/V76-Free.md)。D250 自由球，目录 `d=run/v76-road-tray-D2DvE3Ua`。双步长复现原 2a 的 1,158 行成绩一致，托盘初始文件与原版末批 EMA 逐字节相同，冻结联合课程底盘。执行 `python rl/v76free_probe.py "$d/probe.tsv"`、`python -u rl/v76free_train.py "$d/preflight" --smoke`。独立流 9，51 批最大起始概率比误差 4.96e-5，目标 <2e-4。探索标准差、峰值学习率均从原计划减半后，首个解冻批接受 13 步，最大分组 KL 0.004244，低于 0.01。强化学习 46 项、工具 53 项通过，改学习率后专项 3 项重测通过。

下一条为 `python -u rl/v76free_train.py "$d/road" > "$d/road.log" 2>&1`。正式流 0，1,700 批只训练托盘。驻车问题仍保留，待末批复测。

## 2026-12-25 · Pure 2a-R 双步长 15/18，停止在自由球平地阶段

[结果与复测命令](../v76/V76-Tray-R.md) · [归档](../../../reference/rl-v76/pure/tray-flat-r/) · [18 构型放行表](../../../reference/rl-v76/pure/tray-flat-r/gate-2a.tsv)。D250，`d=run/v76tray-r-c6MtYAKF`，`w=reference/rl-v76/pure/joint/ema.npy`。执行 `python -u rl/v76pure_train.py "$d/train" --tray-from "$w" --tray-park`，`python rl/v76tray_eval.py "$d/train/batch-3200" "$d/final"` 和报告所列诊断、归档。流 0，种子 1662000000，3,200 批共 19,660,800 拍，525.74 秒。底盘、初始权重与 64 组场地均核对一致。原生 124 项、V76 相关 9 项、纯 PPO 43 项和工具 53 项通过。归档哈希通过，独立进程复测 1,158 行评分逐字节相同。

末批 EMA，1 ms / 0.5 ms。830 mm 末 24 秒俯仰 0.175° / 0.175°，横滚 0.307° / 0.303°。18 种构型最大净位移 4.05 / 4.01 mm，730 mm 两模式及 980 mm 固定质量俯仰超过 0.20°，两档仅 15/18。平地 69/69、站立抗扰 24/24、标准档 20/20、再起步 6/6、双向受推 2/2。运动档 0/4。开发道路双步长各过 30/48，完赛 40 / 41 场，丢了沟槽 005。原 30 场球距 RMS 从 9.20 / 9.18 增至 13.24 / 13.25 mm。2,896 批触发 KL 减半，实际接受更新从 32,757 降至 12,627 步。驻车噪声下降，横滚仍在 32 秒后增大。未回选、未追加训练、未进 2b、未改控制器和奖励，未做实车或实体手柄实驾。

下次按报告设置环境变量，执行 `d=$(mktemp -d run/v76tray-r-check-XXXXXXXX)` 和 `python rl/v76tray_eval.py reference/rl-v76/pure/tray-flat-r "$d/final" > "$d/final.log" 2>&1`。先讨论剩余慢摆和共享更新受限，不自动训练。

## 2026-12-25 · 2a-R 配对复核工具

[对照方法](../v76/V76-Tray-R.md)。目录 `run/v76tray-r-c6MtYAKF`。正式训练的初始权重与原版 2a 逐字节相同，配置仅多两个驻车探索参数。D250，流 0，种子 1662000000。已执行 `python rl/v76tray_pairs.py "$d/F"`，V7.5-F 的 96 行与旧表一致。原版 2a 同模型交叉回算 8 行一致，386 对全部无差异，固定 30 场两档分别为 9.202、9.181 mm。托盘 8 项、工具 53 项通过。

用 `python rl/v76tray_eval.py "$d/train/batch-1000" "$d/q-1000" --quick --workers 4` 在 1 ms 下预检。平地 52/69，全部完赛，17 场球距超限，830 mm 俯仰 0.102°、横滚 0.481°。等第 3,200 批 EMA 复测，未回选。

## 2026-12-25 · 2a-R 训练前驻车探索对照通过

D250，冻结联合课程底盘，目录 `d=run/v76tray-r-c6MtYAKF`。按 [2a 环境](../../V76-Tray.md#短测与复现)设置变量。先执行 `python rl/v76tray_eval.py reference/rl-v76/pure/tray-flat "$d/baseline"`，与原版归档全表逐字节一致。训练专用开关 `--tray-park` 只在上一拍已锁存、本拍原始指令为零且实测运动小的时候缩小托盘探索。两轴最小倍率 1/5，收缩下界 0.005，始终不放大驾驶标准差。采样、概率比和分组 KL 共用动作前倍率，轮端不探索。

执行 `python rl/v76tray_probe.py reference/rl-v76/pure/tray-flat "$d/check.tsv" --compare-noise`。固定原版末批 EMA 的双步长观测、64 组噪声，0.004 rad 超限比例由 92.29% / 92.35% 降到 36.42% / 36.56%。再用 `python -u rl/v76pure_train.py "$d/smoke" --tray-from "$w" --tray-park --smoke` 跑流 9 的 51 批。初始概率比误差最大 1.91e-6，接受的 parked / scaled KL 最大 0.009881 / 0.009970，33 批减半，平均接受 7.22 步，无撤销。±1 N·s 受推后下一拍恢复全探索。原生 CTest 124 项、V76 相关 9 项、纯 PPO 41 项、工具 53 项及接口自测通过。

下一条命令为 `python -u rl/v76pure_train.py "$d/train" --tray-from "$w" --tray-park > "$d/train.log" 2>&1`。固定流 0、种子 1662000000、3,200 批末批 EMA。只做这一轮，双步长复核后停止，不进 2b。

## 2026-12-25 · 2a 自由球动作通过，驻车俯仰超标，按计划暂停

[结果和复现命令](../../V76-Tray.md) · [联合课程底盘](../../../reference/rl-v76/pure/joint/) · [托盘归档](../../../reference/rl-v76/pure/tray-flat/)。D250，流 0、种子 1662000000，`d=run/v76tray-1fmLVgEu`。执行 `python -u rl/v76pure_train.py "$d/train" --tray-from reference/rl-v76/pure/joint/ema.npy` 和 `python rl/v76tray_eval.py "$d/train/batch-3200" "$d/final"`。3,200 批，19,660,800 拍，用时 686.17 秒。末批 EMA 双步长复跑 386 行全部字段一致，两份模型归档校验通过。原生 CTest 124 项、V7.6 相关 9 项、纯 PPO 相关单测 39 项、工具 53 项通过。

1 ms / 0.5 ms。平地 M3 30/30、急停 13/13、双向 S 弯 26/26，站立抗扰 24/24、标准档 20/20。运动档 0/4，飞智两种场地都跑满 127.92 秒，仅平地通过。开发道路 31/48，完赛 41/48，较 V7.5-F 救回沟槽 005，丢了上坡 018 和混合路 035。共同通过 30 场，1 ms 球距 RMS 从 10.33 降至 9.20 mm，速度 MAE 从 0.0144 升至 0.0186 m/s。

830 mm 固定质量构型 128 秒净位移 2.53 / 2.63 mm，末 24 秒俯仰 0.401° / 0.400°，门槛 <0.20°。18 构型仅 5 种过线。横滚慢摆在 32 秒后变明显。离线回算显示目标对球速敏感，训练噪声可能削弱平滑项的效果，尚无闭环因果验证。未回选或手调权重，未进入 2b、联合微调、多种子、公开或盲测，未用实体手柄实驾。

按报告设置环境变量后可直接复现。执行 `d=$(mktemp -d run/v76tray-check-XXXXXXXX)` 和 `python rl/v76tray_eval.py reference/rl-v76/pure/tray-flat "$d/final" > "$d/final.log" 2>&1`。下一轮若继续，优先做同种子、同预算、仅改变驻车训练探索尺度的纯 PPO 对照，保持原驾驶输入和全部双步长门槛。

## 2026-12-25 · 2a 双步长验收入口

[托盘复测](../../V76-Tray.md)复用原生评分。流 0 正式训练期间，在独立目录用 `python rl/v76tray_pairs.py "$d/F"` 复现 V7.5-F 的开发道路 96/96，逐项核对通过、终止、时间、球距和三组跟踪指标。第 500 批托盘双步长各过 32/69，驻车 18/18，配对表覆盖 96 场。第 1,000 批 1 ms 预检过 69/69，第 1,500 批 67/69。未回选。相关 39 项、工具 53 项通过。

待末批执行 `python rl/v76tray_eval.py "$d/train/batch-3200" "$d/final"`，另与 F 配对。第 3,200 批决定是否放行，不用中途预检代替。

## 2026-12-25 · 2a 接入与跨组短测完成

[训练约定与命令](../../V76-Tray.md)。D250 自由球，`d=run/v76tray-1fmLVgEu`，用 `python -u rl/v76pure_train.py "$d/smoke" --tray-from reference/rl-v76/pure/joint/ema.npy --smoke` 测了 51 批，流 9、种子 1652100000。底盘不更新、不探索，托盘初始概率比最大误差 1.91e-6。双步长训练和评测的手柄、脚本、球距与前馈对齐。接口 smoke、原生 124 项、V7.6 相关 CTest 9 项、纯 PPO 相关单测 37 项和工具 53 项通过。

下一条命令为 `python -u rl/v76pure_train.py "$d/train" --tray-from reference/rl-v76/pure/joint/ema.npy > "$d/train.log" 2>&1`。固定预算 3,200 批，使用流 0、种子 1662000000，从新托盘权重起步。最终双步长门槛尚未测。
