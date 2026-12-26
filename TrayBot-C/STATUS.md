# TrayBot 开发与验收记录

## 2026-12-26 · 开发机实验数据去重

项目占用从 9.12 GiB 降至 7.89 GiB。移除 3,611 份重复轨迹和遥测、1,869 份已有正式归档的副本和 26 份重复工具。另将 9 份旧遥测压为同目录的 `telemetry.csv.zst`。清理后按原文件 SHA-256 核对全部 5,515 项，并在临时目录试恢复。手柄实录等六份历史压缩包、`reference/` 和最近一次 V7.6 验收目录校验一致。

清单与恢复工具仅存于本机。进入 TrayBot-C 并使用 traybot 环境，执行 `z=run/cleanup-ifbWpWTM` 和 `python "$z/restore.py" --check` 可复核。要恢复单个文件，将 `--check` 换成 `$z/plan.tsv` 的第二列原路径。后续清理请保留第三列所指的源文件。

## 2026-12-26 · V7.6 行驶与驻车组合验收完成

[验收结论](docs/V76-Accept.md)与[逐场数据](reference/rl-v76/pure/accept/)。D250，Joint 底盘种子 1660000000，2a 行驶和 Split 驻车均为 1662000000、流 0。冻结单种子，未调参或回选。两档步长平地 69/69、站立 24/24、标准档 20/20、驻车 18/18，最差净位移 3.74 mm、末 24 秒俯仰 0.109°，门槛 10 mm、0.20°。驾驶场飞智回放完赛但球距峰值 149.47 / 160.36 mm，运动档 0/4。CPU 0 决策拍完整控制 P99 为 40.08 µs。未测实体手柄、异步桌面负载或多训练种子。

新盲测 1986000001～1986000240 已一次跑完，常规 96/104、挑战 62/104、边界 9/32。挑战比 2a 多过 1 场，比 V2.1 少过 24 场，39 场完赛失分中有 36 场速度超限，上下坡分别慢 0.169、快 0.141 m/s。该清单已揭晓，勿重用做独立验收。保留组合供比较，未更改默认控制器。

在 `d=run/v76-accept-XIselQ4W` 下依次完成 `python rl/v76_exam.py "$d" blind`、`python rl/v76_drive_exam.py "$d"`、`python rl/v76_review.py "$d" blind manual`、`python rl/v76_exam.py "$d" timing`、`python rl/v76_review.py "$d" verify`。复核 3,880 条同场评分、352 局驾驶与 386 条开发记录。归档校验通过，保留输入、日志、逐局结果与失败片段，移除本次临时逐帧数组 11.13 GiB。工具测试 53 项及自由球与双分支测试 8 项通过。下次从 `PYTHONPATH=build-rl:rl:tools python rl/v76_accept.py check reference/rl-v76/pure/accept/freeze` 开始，已在归档目录复核 468 场一致。

## 2026-12-26 · V7.6 组合公开与专项复测

`d=run/v76-accept-XIselQ4W`。D250 原门槛，同场运行 `python rl/v76_exam.py "$d" public special half`，再用 `python rl/v76_review.py "$d" public special half` 复核。原生 MPC 的公开表逐字节匹配。候选常规 145/156、挑战 96/156、边界 10/40。挑战上下坡均未过，速度均差分别为 −0.157 和 +0.131 m/s。M3 30/30，M4 200/200，急停与 S 弯全过。91 场半步长有 6 场转过、1 场转失，标准混合路两档均 8/16。9 份压缩逐场表与原数据一致，见 [验收报告](docs/V76-Accept.md)。已按冻结配置启动 240 场留出与驾驶检查，切勿重复运行盲测。下一步在独占 CPU 0 时运行 `python rl/v76_exam.py "$d" timing`。

## 2026-12-26 · 冻结 V7.6 行驶与驻车组合，完成原生入口预检

D250，主候选为 2a 行驶与 Split 驻车，底盘保持 Joint 末批。模型与清单见 [冻结记录](reference/rl-v76/pure/accept/freeze/seal.json)，[验收约定](docs/V76-Accept.md)。`d=run/v76-accept-XIselQ4W`，`python rl/v76_accept.py freeze "$d/freeze"` 生成新留出 104 / 104 / 32 场，种子 1986000001～1986000240。旧扫描器不支持列表型训练配置，改为递归扫描，并核对速度与镜像。未用新样本调参。

`python rl/v76_accept.py check "$d/freeze"` 通过，2a 和 Split 各 117 场双步长共 468 场与原始开发评分一致。原生 CTest 124 项、build-rl 的 V7 相关测试 16 项、接口自测、工具 53 项与 Split 3 项通过。公开组开始复测，下一步核对 `$d/public/mpc21.tsv` 与原表，盲测尚未执行。

## 2026-12-26 · Pure 2a-Split 双分支自由球托盘通过全项平地与驻车门槛，V7.6 收口

**双步长通过平地 69/69、站立 24/24、标准档 20/20、再起步 6/6、18 构型 128 秒驻车 18/18，开发道路保持 31/48（完赛 41/48）。** [完整报告](docs/V76-Tray-Split.md) · [末批归档](reference/rl-v76/pure/tray-split/)。D250，1 ms / 0.5 ms，末批 EMA 关闭探索，无事后校零或检查点回选。18 构型驻车最差净位移 3.78 / 3.74 mm，最差俯仰 0.1083° / 0.1083°（门槛 <0.20°），主车 830 mm 俯仰 0.0897° / 0.0898°、横滚 0.1154° / 0.1153°。开发道路逐场与 2a 相同（31/48），固定 30 场球距 RMS 均值 13.55 / 13.54 mm（高于 2a 的 9.20 mm，低于 30 mm 门槛），速度 MAE 0.01801 / 0.01820 m/s。运动档 0/4，飞智平地通过、驾驶场完赛但球距超限，未做实体手柄实驾、多种子、公开 352 场及盲测。

目录 `run/v76-split-20261226`。冻结 `reference/rl-v76/pure/joint/ema.npy`，轮端零探索。托盘拆为按因果锁存位 `x[199] > 0.5` 精确路由的两个独立镜像 MLP（`drive` / `park`），各自独立优化器、可学习 `std`（无强压上界）与 `<=0.01` KL 护栏，共享完整轨迹 GAE 与 Critic，沿用 2a 纯平地配额与原奖励（仅升格每组 2 条驻车为 128 s / 64 s 静停）。流 9 51 批短测最大起始概率比误差 1.91e-6。正式种子 1662000000、流 0 运行 `python -u rl/v76split_train.py run/v76-split-20261226/train`，3,600 批共 22,118,400 拍，耗时 762.46 s，`drive` / `park` 分别接受 35,133 / 37,134 步，均零拒绝。

`build-rl` V76 CTest 9/9、训练单测 54/54（含 `rl/test_v76split.py` 3 项）、工具单测 53/53 通过。归档 SHA-256 校验通过，独立进程重跑 `python rl/v76free_eval.py "$d/replay" --source reference/rl-v76/pure/tray-split` 共 772 行评分与 `scores.tsv.gz` 逐字节一致。V7.6 纯 PPO 实验到此收口，保留 `2a` 作动态对照，不改默认控制器。

## 2026-12-26 · Pure 2-Joint 单阶段托盘训练收口

**保留原版 2a 作动态对照，停止本轮训练。** [完整报告](docs/V76-Tray-Joint.md)。D250，1 ms / 0.5 ms，末批 EMA 的驻车从 5/18 提到 15/18，最差位移 2.91 / 3.04 mm，三种构型俯仰仍超过 0.20°。平地 51/69，站立 24/24，标准档 20/20。开发道路完赛均为 41/48，通过 25 / 24 场，未达到 31 场。固定 30 场球距 RMS 均值 23.52 / 23.50 mm，超过 10 mm 目标。1 ms 起步段合并球距 RMS 从 11.29 升到 46.51 mm，同一份 2a 输入下新策略给的起步托盘前倾角较小，未见云台力矩饱和。

`d=run/v76-tray-joint-3rzai5Q5`，`p=reference/rl-v76/pure`，运行 `python -u rl/v76pure_train.py "$d/mixed" --tray-from "$p/joint/ema.npy" --tray-joint`。种子 1662000000，流 0，场景从 1700000000 起。冻结底盘，轮端零探索，托盘从零训练 4,900 批共 30,105,600 拍，耗时 2,097.96 秒。权重、训练曲线与失败记录在 `reference/rl-v76/pure/tray-mixed/`，同场与同输入诊断在 `reference/rl-v76/pure/mixed-results/`。两份归档校验通过，复跑 772 行评分逐字节一致。仅清理本轮有相同副本的 257 份轨迹，约 54 MiB。

原生 CTest 124 项、build-rl 的 V76 测试 9 项、训练相关 Python 测试 51 项和工具测试 53 项通过。按计划未扩种子、未上公开清单和独立盲测，飞智仅做指令回放。复测按报告设置环境，运行 `out=$(mktemp -d run/v76-mixed-XXXXXXXX) && python rl/v76free_eval.py "$out/replay" --source reference/rl-v76/pure/tray-mixed > "$out/replay.log" 2>&1`。

## 2026-12-26 · 核对 2-Joint 检查点与覆盖统计

D250，`d=run/v76-tray-joint-3rzai5Q5`，种子 1662000000。原版 2a 初始随机权重匹配。正式训练第 500 批，1 ms 中途关探索，18 种驻车通过，3 m/s M3 为 0/10，急停已完赛但峰值 162.06 mm。最近 250 批平均接受 5.90 步，未整步拒绝。按原配方继续到 4,900 批。

`python -m unittest -v rl/test_v76joint.py rl/test_v76pure*.py rl/test_v76tray*.py rl/test_v76free.py` 51 项、工具 53 项、build-rl 的 V76 测试 9 项通过。验证旧 2b 的归档汇总、窗口与课程统计不变。V7.5-F 双步长 96 行已核对。下一步末批运行 `python rl/v76free_eval.py "$d/mixed-final" --source "$d/mixed/batch-4900"`。

## 2026-12-26 · 2-Joint 入口和独立流短测通过

D250，`d=run/v76-tray-joint-3rzai5Q5`。[复现与预算](docs/V76-Tray-Joint.md)。原生 CTest 124 项、接口自测、训练 50 项、工具 53 项通过。独立种子 1652100000、流 9，`--tray-joint --smoke` 首 51 批平均接受 11.71 步，11 批减半，0 次整步拒绝，起始概率比误差 1.91e-6，接受 KL 小于 0.01。底盘逐拍无探索并核对托盘前馈。下一步 `python -u rl/v76pure_train.py "$d/mixed" --tray-from "$p/joint/ema.npy" --tray-joint` 跑唯一正式种子 1662000000。

## 2026-12-26 · Pure 2-Joint 固定条件与基线
按[单阶段方案](docs/V76-Tray-Joint.md)追加一轮独立托盘训练。D250，`d=run/v76-tray-joint-3rzai5Q5`，`p=reference/rl-v76/pure`。已校验 2a 的 SHA 并运行 `python rl/v76free_eval.py "$d/base" --source "$p/tray-flat"`，双步长原始及 EMA 共 772 行与归档完全一致。平地 69/69、道路 31/48、驻车 5/18。下一步用 51 批独立流核对倍率、动作回放与 KL 后启动 4,900 批，不回选。

## 2026-12-26 · V7.6 纯 PPO 自由球收口，保留 2a 作动态对照

[结果与完整命令](docs/V76-Free.md) · [同场表](reference/rl-v76/pure/free-results/) · [冻结组](reference/rl-v76/pure/tray-frozen/) · [联合组](reference/rl-v76/pure/tray-joint/)。D250，8/4 N·m，1 ms / 0.5 ms，`d=run/v76-road-tray-D2DvE3Ua`，`p=reference/rl-v76/pure`。在 2b 末批基础上运行 `python -u rl/v76free_train.py "$d/frozen" --branch frozen` 和同样的 joint 组。种子 1664000000，流 0，每组 2,450 批，含 50 批价值预热。并行训练各耗 1,240.47、1,340.17 秒。按末批 EMA 关探索复测，不做事后校零或检查点回选。

- V2.1 开发道路 36/48。2a、2b 均 31/48。固定 30 场主步长球距 RMS 依次为 3.38、9.20、10.85 mm。2a 的驻车仍为 5/18。
- A 道路 32 / 31，唯一净增的混合路 035 在半步长速度 MAE 为 0.100038 m/s。平地 60/69，驻车 14/18，站立抗扰 0/24，全部站满但球距 RMS 超 10 mm。B 道路 30 / 30，丢沟槽 005，平地 64/69，站立抗扰 24/24，驻车 0/18，全部净位移超 10 mm。两组都完赛 41/48、标准档 20/20，运动档 0/4 和 1/4。3 m/s 急停主步长球距峰值 124.59、111.70 mm。
- 两次独立加载各 772 行评分逐字节一致，核对完整课程、预热、哈希及训练 48 项、工具 53 项单测。仅清理逐字节相同的 552 个临时 npz，释放 161 MiB。下一次复核先按文档设置新目录，运行 `python rl/v76free_eval.py "$d/joint-replay" --source "$p/tray-joint" --joint`。
- 本轮到此结束。单种子未通过全部要求，不更新默认控制器，不追加训练、公开 352 场或新盲测。手柄结果来自实录回放，本轮未做实体实驾。

## 2026-12-26 · Pure 3 中途制动退步

D250，同一正式训练的第 1,000 批，1 ms 关闭探索。[逐场与轨迹](reference/rl-v76/pure/free-mid/)，[复现与回算](docs/V76-Free.md)。A 冻结、B 联合分别通过平地 56/69、60/69，失分都涉及球距峰值。3 m/s 急停峰值 145.55 / 129.52 mm，2b 为 87.15 mm。相同 2a 输入下制动倾角幅值减小。回算原奖励确认制动段有扣分，原分段轨迹和同输入表逐字节不变。训练 48 项与工具 53 项单测通过。

不改训练，不按中途结果换权重。下一条复现命令为 `python rl/v76free_eval.py "$d/frozen-final" --source "$d/frozen/batch-2450"`，联合另带 `--joint`。

## 2026-12-26 · Pure 3 分支一致性与 2b 逐场差距

D250，`d=run/v76-road-tray-D2DvE3Ua`。种子 1664000000、流 0，按[等预算分支](docs/V76-Free.md)启动 frozen 和 joint。前 50 批分组价值误差、第 1 与第 51 批采样哈希完全一致。加入归档前配置与权重校验、两组完整课程核对及固定球诊断列。短测文件交换检验能拒绝采样哈希或预热记录差异。复验 2b 归档 772 行，训练 48 项和工具 53 项单测通过。

`python rl/v76free_compare.py "$p/free-mpc.tsv" "$d/compare-test" 2a=$p/tray-flat 2a-R=$p/tray-flat-r 2b=$p/tray-road` 核对双步长。V2.1 与 2b 都跑完相同的 41 场。五场差距里四场在速度，一场在球距峰值。三场速度误差在固定球时就已超限。两组训练中，下一步 `python rl/v76free_eval.py "$d/joint-final" --source "$d/joint/batch-2450" --joint`，冻结组不带 `--joint`。

## 2026-12-26 · Pure 3 对照入口与配对短测

D250，`d=run/v76-road-tray-D2DvE3Ua`。按 [复现命令](docs/V76-Free.md) 运行 `python -u rl/v76free_train.py "$d/pair-joint" --branch joint --smoke` 及 frozen 组。短测种子 1654100000、流 9。两组初始权重、采样第 1 和 51 批、解冻首步后的托盘 EMA 完全相同。联合组起始概率比最大误差 0.000120，小于 0.0002，5 个入口单测通过。下一步用 `python -u rl/v76free_train.py "$d/frozen" --branch frozen` 和 joint 组各 2,450 批，按末批关闭探索双步长复测。正式成绩待测。

## 2026-12-26 · Pure 2b 双步长 31/48，制动精度下降

[结果与复现](docs/V76-Free.md) · [归档](reference/rl-v76/pure/tray-road/)。D250，`d=run/v76-road-tray-D2DvE3Ua`，种子 1663000000，`python -u rl/v76free_train.py "$d/road"` 实跑 1,700 批，612.79 秒。运行报告所列原生双步长、分段回算、同输入诊断、归档和复测，训练单测 47 项、工具 53 项、SHA-256 及独立进程复跑 772 行一致。

两档均平地 69/69、标准档 20/20、站立 24/24、运动档 0/4。驻车 4/18，830 mm 俯仰 0.367° / 0.368°，超出 0.20°。道路与 2a 逐场通过和完赛相同，31/48、41/48。固定 30 场球距 RMS 从 9.20 / 9.18 涨至 10.85 / 10.83 mm，增量集中于制动。2b 不替代 2a。下一步按同起点等预算做冻结与联合训练对照。未做额外种子、公开、盲测或实驾。复现用 `python rl/v76free_eval.py "$d/check" --source reference/rl-v76/pure/tray-road`。

## 2026-12-26 · 复核自由球同场评分

D250，两档步长，`d=run/v76-road-tray-D2DvE3Ua`。[复现命令](docs/V76-Free.md#同场对照)。执行 `python rl/v76free_eval.py "$d/mpc.tsv" --mpc --workers 6` 重跑 V2.1，234 场与前次同场记录一致。V7.5-F 的 96 场原生复跑通过，原版 2a 对 F 配对表逐字节一致。用新评测入口复跑原版 1 ms 的 193 场，与原评分一致。12 项相关测试、53 项工具测试通过，增加底盘配对防错后专项 4 项通过。

2b 第 500 批只做过程检查，平地 69/69、道路 30/48、驻车 4/18，未回选。下一步等末批 1,700，复测两档并保留第一处退步。

## 2026-12-26 · Pure 2b 续训接口和短测通过

[方案和命令](docs/V76-Free.md)。D250 自由球，目录 `d=run/v76-road-tray-D2DvE3Ua`。双步长复现原 2a 的 1,158 行成绩一致，托盘初始文件与原版末批 EMA 逐字节相同，冻结联合课程底盘。执行 `python rl/v76free_probe.py "$d/probe.tsv"`、`python -u rl/v76free_train.py "$d/preflight" --smoke`。独立流 9，51 批最大起始概率比误差 4.96e-5，目标 <2e-4。探索标准差、峰值学习率均从原计划减半后，首个解冻批接受 13 步，最大分组 KL 0.004244，低于 0.01。强化学习 46 项、工具 53 项通过，改学习率后专项 3 项重测通过。

下一条为 `python -u rl/v76free_train.py "$d/road" > "$d/road.log" 2>&1`。正式流 0，1,700 批只训练托盘。驻车问题仍保留，待末批复测。

## 2026-12-25 · Pure 2a-R 双步长 15/18，停止在自由球平地阶段

[结果与复测命令](docs/V76-Tray-R.md) · [归档](reference/rl-v76/pure/tray-flat-r/) · [18 构型放行表](reference/rl-v76/pure/tray-flat-r/gate-2a.tsv)。D250，`d=run/v76tray-r-c6MtYAKF`，`w=reference/rl-v76/pure/joint/ema.npy`。执行 `python -u rl/v76pure_train.py "$d/train" --tray-from "$w" --tray-park`，`python rl/v76tray_eval.py "$d/train/batch-3200" "$d/final"` 和报告所列诊断、归档。流 0，种子 1662000000，3,200 批共 19,660,800 拍，525.74 秒。底盘、初始权重与 64 组场地均核对一致。原生 124 项、V76 相关 9 项、纯 PPO 43 项和工具 53 项通过。归档哈希通过，独立进程复测 1,158 行评分逐字节相同。

末批 EMA，1 ms / 0.5 ms。830 mm 末 24 秒俯仰 0.175° / 0.175°，横滚 0.307° / 0.303°。18 种构型最大净位移 4.05 / 4.01 mm，730 mm 两模式及 980 mm 固定质量俯仰超过 0.20°，两档仅 15/18。平地 69/69、站立抗扰 24/24、标准档 20/20、再起步 6/6、双向受推 2/2。运动档 0/4。开发道路双步长各过 30/48，完赛 40 / 41 场，丢了沟槽 005。原 30 场球距 RMS 从 9.20 / 9.18 增至 13.24 / 13.25 mm。2,896 批触发 KL 减半，实际接受更新从 32,757 降至 12,627 步。驻车噪声下降，横滚仍在 32 秒后增大。未回选、未追加训练、未进 2b、未改控制器和奖励，未做实车或实体手柄实驾。

下次按报告设置环境变量，执行 `d=$(mktemp -d run/v76tray-r-check-XXXXXXXX)` 和 `python rl/v76tray_eval.py reference/rl-v76/pure/tray-flat-r "$d/final" > "$d/final.log" 2>&1`。先讨论剩余慢摆和共享更新受限，不自动训练。

## 2026-12-25 · 2a-R 配对复核工具

[对照方法](docs/V76-Tray-R.md)。目录 `run/v76tray-r-c6MtYAKF`。正式训练的初始权重与原版 2a 逐字节相同，配置仅多两个驻车探索参数。D250，流 0，种子 1662000000。已执行 `python rl/v76tray_pairs.py "$d/F"`，V7.5-F 的 96 行与旧表一致。原版 2a 同模型交叉回算 8 行一致，386 对全部无差异，固定 30 场两档分别为 9.202、9.181 mm。托盘 8 项、工具 53 项通过。

用 `python rl/v76tray_eval.py "$d/train/batch-1000" "$d/q-1000" --quick --workers 4` 在 1 ms 下预检。平地 52/69，全部完赛，17 场球距超限，830 mm 俯仰 0.102°、横滚 0.481°。等第 3,200 批 EMA 复测，未回选。

## 2026-12-25 · 2a-R 训练前驻车探索对照通过

D250，冻结联合课程底盘，目录 `d=run/v76tray-r-c6MtYAKF`。按 [2a 环境](docs/V76-Tray.md#短测与复现)设置变量。先执行 `python rl/v76tray_eval.py reference/rl-v76/pure/tray-flat "$d/baseline"`，与原版归档全表逐字节一致。训练专用开关 `--tray-park` 只在上一拍已锁存、本拍原始指令为零且实测运动小的时候缩小托盘探索。两轴最小倍率 1/5，收缩下界 0.005，始终不放大驾驶标准差。采样、概率比和分组 KL 共用动作前倍率，轮端不探索。

执行 `python rl/v76tray_probe.py reference/rl-v76/pure/tray-flat "$d/check.tsv" --compare-noise`。固定原版末批 EMA 的双步长观测、64 组噪声，0.004 rad 超限比例由 92.29% / 92.35% 降到 36.42% / 36.56%。再用 `python -u rl/v76pure_train.py "$d/smoke" --tray-from "$w" --tray-park --smoke` 跑流 9 的 51 批。初始概率比误差最大 1.91e-6，接受的 parked / scaled KL 最大 0.009881 / 0.009970，33 批减半，平均接受 7.22 步，无撤销。±1 N·s 受推后下一拍恢复全探索。原生 CTest 124 项、V76 相关 9 项、纯 PPO 41 项、工具 53 项及接口自测通过。

下一条命令为 `python -u rl/v76pure_train.py "$d/train" --tray-from "$w" --tray-park > "$d/train.log" 2>&1`。固定流 0、种子 1662000000、3,200 批末批 EMA。只做这一轮，双步长复核后停止，不进 2b。

## 2026-12-25 · 2a 自由球动作通过，驻车俯仰超标，按计划暂停

[结果和复现命令](docs/V76-Tray.md) · [联合课程底盘](reference/rl-v76/pure/joint/) · [托盘归档](reference/rl-v76/pure/tray-flat/)。D250，流 0、种子 1662000000，`d=run/v76tray-1fmLVgEu`。执行 `python -u rl/v76pure_train.py "$d/train" --tray-from reference/rl-v76/pure/joint/ema.npy` 和 `python rl/v76tray_eval.py "$d/train/batch-3200" "$d/final"`。3,200 批，19,660,800 拍，用时 686.17 秒。末批 EMA 双步长复跑 386 行全部字段一致，两份模型归档校验通过。原生 CTest 124 项、V7.6 相关 9 项、纯 PPO 相关单测 39 项、工具 53 项通过。

1 ms / 0.5 ms。平地 M3 30/30、急停 13/13、双向 S 弯 26/26，站立抗扰 24/24、标准档 20/20。运动档 0/4，飞智两种场地都跑满 127.92 秒，仅平地通过。开发道路 31/48，完赛 41/48，较 V7.5-F 救回沟槽 005，丢了上坡 018 和混合路 035。共同通过 30 场，1 ms 球距 RMS 从 10.33 降至 9.20 mm，速度 MAE 从 0.0144 升至 0.0186 m/s。

830 mm 固定质量构型 128 秒净位移 2.53 / 2.63 mm，末 24 秒俯仰 0.401° / 0.400°，门槛 <0.20°。18 构型仅 5 种过线。横滚慢摆在 32 秒后变明显。离线回算显示目标对球速敏感，训练噪声可能削弱平滑项的效果，尚无闭环因果验证。未回选或手调权重，未进入 2b、联合微调、多种子、公开或盲测，未用实体手柄实驾。

按报告设置环境变量后可直接复现。执行 `d=$(mktemp -d run/v76tray-check-XXXXXXXX)` 和 `python rl/v76tray_eval.py reference/rl-v76/pure/tray-flat "$d/final" > "$d/final.log" 2>&1`。下一轮若继续，优先做同种子、同预算、仅改变驻车训练探索尺度的纯 PPO 对照，保持原驾驶输入和全部双步长门槛。

## 2026-12-25 · 2a 双步长验收入口

[托盘复测](docs/V76-Tray.md)复用原生评分。流 0 正式训练期间，在独立目录用 `python rl/v76tray_pairs.py "$d/F"` 复现 V7.5-F 的开发道路 96/96，逐项核对通过、终止、时间、球距和三组跟踪指标。第 500 批托盘双步长各过 32/69，驻车 18/18，配对表覆盖 96 场。第 1,000 批 1 ms 预检过 69/69，第 1,500 批 67/69。未回选。相关 39 项、工具 53 项通过。

待末批执行 `python rl/v76tray_eval.py "$d/train/batch-3200" "$d/final"`，另与 F 配对。第 3,200 批决定是否放行，不用中途预检代替。

## 2026-12-25 · 2a 接入与跨组短测完成

[训练约定与命令](docs/V76-Tray.md)。D250 自由球，`d=run/v76tray-1fmLVgEu`，用 `python -u rl/v76pure_train.py "$d/smoke" --tray-from reference/rl-v76/pure/joint/ema.npy --smoke` 测了 51 批，流 9、种子 1652100000。底盘不更新、不探索，托盘初始概率比最大误差 1.91e-6。双步长训练和评测的手柄、脚本、球距与前馈对齐。接口 smoke、原生 124 项、V7.6 相关 CTest 9 项、纯 PPO 相关单测 37 项和工具 53 项通过。

下一条命令为 `python -u rl/v76pure_train.py "$d/train" --tray-from reference/rl-v76/pure/joint/ema.npy > "$d/train.log" 2>&1`。固定预算 3,200 批，使用流 0、种子 1662000000，从新托盘权重起步。最终双步长门槛尚未测。

## 2026-12-25 · 联合课程通过，冻结底盘

[联合课程报告与复现命令](docs/V76-Joint.md)，[末批归档](reference/rl-v76/pure/joint/)。D250 固定球，流 0，种子 1660000000，`d=run/v76joint-nuyN1mIK`。执行 `python -u rl/v76pure_train.py "$d/train" --joint`，9,750 批、59,904,000 拍、3,421.14 秒。无事后标定，按约定取末批 EMA。SHA256SUMS 通过，从归档复测 296 行道路、1,312 行平地和驾驶记录及汇总逐字节一致。联合课程与纯 PPO 34 项、工具 53 项通过。

依次为 1 ms / 0.5 ms。平地四种摆盘各 69/69，驻车 18/18、最差 3.51 / 3.48 mm，再起步 6/6、标准档 20/20，3 m/s 水平盘十车速度 MAE 0.01142 / 0.01140 m/s，满足 ≤0.020。水平道路 32/48，随动 31/48，均完赛 40 场，达到两种盘面各过 31 场、完赛 40 场的要求。1a 原有 29 场全保住。固定球 V2.1 水平盘仍多过 5 场。运动档 3/4，纵推 0/4，6° 上坡停车后 24 秒内最大位移 2.08 m。未用公开或盲测清单。

下一步用 `python rl/v76pure_road.py reference/rl-v76/pure/joint/ema.npy "$d/roads"` 在新目录复核冻结模型。底盘锁定，仅训练 2a 自由球托盘。当前通过的是固定球底盘测试，尚未验证自由球。

## 2026-12-25 · 同一机械构型的驻车偏差

第 7,000 批高速误差 0.01962 m/s，水平和随动道路各过 32 场，但驻车只过 6/18。执行 [875 mm 同车试验](docs/V76-Joint.md#同一副车只改质量模式标记)，输出 `run/v76joint-nuyN1mIK/equal-probe.tsv`。两种立柱模式在这里的实际质量和尺寸相同，只切换模式时，理想锁存观测的共模轮速增量从 0.087 变为 0.357 rad/s，仿真位移从 5.70 变为 22.55 mm，半步长 5.99 和 22.50 mm。Pure 1a 同条件分别为 2.77 和 0.89 mm。联合与纯 PPO 34 项、工具 53 项通过。待末批用 `python rl/v76joint_park.py` 复核。

## 2026-12-25 · 联合训练中途的锐边复核准备

第 4,500、5,000、5,500 批的 1 ms 两种摆盘道路通过数都达到 31～32，完赛 40～41，驻车仍未过。为检查台阶 015 和沟槽 017 的改善是否只对特定接触时刻有效，按[相位复核](docs/V76-Joint.md#锐边相位敏感性)运行 `python rl/v76joint_phase.py`。在 `run/v76joint-nuyN1mIK/phase-{a,mpc}.tsv` 中，三条锐边各十档偏移，1a 在 1 ms 原侧和换侧均 0/30，0.5 ms 各 1/30，V2.1 轮端四组均为 30/30。无偏移原侧和归档一致，工具 53 项通过。联合末批权重待训练结束后按同一命令检查，不纳入选模。

## 2026-12-25 · 联合训练第 1,000 批的驻车回退

运行目录 `run/v76joint-nuyN1mIK`。第 500、1,000 批水平盘的道路通过数分别为 34、30，完赛均为 39。五条原失分坡路入坡后 1.2～1.6 s 速度 MAE 均值 0.285、0.273 m/s，对照 1a 的 0.358。见 `train/batch-1000/development/events.tsv`。驻车从 12/18 降到 0/18，均完成 128 秒。第 1,000 批 18 种构型的静止轮速偏置全部为负，按局部斜率推算偏移 52～115 mm，锁存后实测 52～114 mm。已用前十组实际数据检查曝光和绘图、用旧对照复核逐场配对，工具 53 项通过。中间权重不参与选择，不校零。下一步等固定预算结束，按[末批复测命令](docs/V76-Joint.md#末批复核与归档)完成双步长检查。

## 2026-12-25 · 联合课程的事件对齐检查

`run/v76joint-nuyN1mIK` 中执行[独立复测](docs/V76-Joint.md#独立检查点复测)。1a 的 8 个事件时刻和长坡 80 个后段速度 MAE 与 `run/v76diag-8plqq3EP` 的独立诊断一致，开发道路水平和随动均通过 29/48、完赛 38/48。联合专项 4 项、工具 53 项通过。训练已从随机初始化启动，初始权重与 1a 的 initial.npy 一致。每 500 批运行 `python rl/v76joint_eval.py "$p/ema.npy" "$p/development"`，末批另外完整复测。当前不作放行结论。

## 2026-12-25 · 固定球底盘联合课程预检

D250，Pure 1a 随机初始化种子 1660000000，沿用其观测和奖励。[方案和命令](docs/V76-Joint.md)。目录 `run/v76joint-nuyN1mIK`。先用 `python rl/v76pure_road.py reference/rl-v76/pure/road-res/ema.npy "$d/roads"` 对齐归档 296 行。正式课程全部 195 组场地构建成功。独立流 9 的 `--joint --smoke` 跑通 51 批和一次切换，初始概率比最大误差 4.77e-6，分组 KL 最大 0.004998 以内。联合与纯 PPO 单测 32 项、工具单测 53 项通过。下一步按文档运行 `python -u rl/v76pure_train.py "$d/train" --joint`，固定 9,750 批。末批闭环待测。

## 2026-12-25 · Pure 1b-Res 完成，暂停在固定球阶段

[报告与复现](docs/V76-Pure-1b-Res.md)和[末批归档](reference/rl-v76/pure/road-res/)。D250，种子 1661000000，流 0，`d=run/v76res-TRKQF2a7`。执行 `python -u rl/v76pure_train.py "$d/road" --road-from reference/rl-v76/pure/flat/ema.npy --residual`，3,250 批共 19,968,000 拍，1,419.82 秒。原生 124 项、V7.6 相关 9 项、纯 PPO 29 项和工具 53 项通过。

依次为 1 ms / 0.5 ms。末批 EMA 四种摆盘平地各 69/69、驻车 18/18，最大 2.80 / 2.52 mm，再起步 6/6、标准档 20/20。3 m/s 速度 MAE 0.03100 / 0.03095 m/s，未满足 ≤0.020。水平盘道路通过 29 / 29、完赛 39 / 40，随动盘通过 29 / 30、完赛 38 / 39，未满足各通过 ≥31、完赛 ≥40。纵推 0/4，运动档 3/4。驻车更新冲突解除，但匀速时残差与底座持续抵消，高速后期欠速。原 29 场保住，水平盘共同通过的平均速度误差从 0.01647 涨至 0.03425 m/s。保留 1a，未追加训练、校零或回选。未启动 2a，未用公开及盲测清单。

从归档复跑 296 行道路、1,312 行平地及驾驶记录逐字节一致。下次按报告设置环境变量，执行 `d=$(mktemp -d run/v76res-XXXXXXXX)` 和 `python rl/v76pure_road.py reference/rl-v76/pure/road-res/ema.npy "$d/roads" > "$d/roads.log" 2>&1`。

## 2026-12-25 · 固定球底盘同场对照

为区分底盘和稳球的影响，在训练之外补了同一固定球模型、同一水平盘或随动盘指令的 V2.1 轮端对照。用原 MPC + recovery 的左右轮请求，云台两路换用与 PPO 完全相同的摆盘与世界系伺服。不会用作教师、奖励或策略输入，也不代替 V2.1 自由球成绩。D250，开发种子 160000000～160000047，`d=run/v76res-TRKQF2a7`，执行 `python rl/v76res_eval.py "$d" --mpc --workers 6`，改用 4 线程另存复跑，`mpc-fixed.tsv` 共 192 行逐字节一致。先 1 ms 后 0.5 ms，水平盘通过 37 / 37，随动盘 36 / 35，均完赛 41/48。原生 124 项、V7.6 相关 9 项、纯 PPO 29 项和工具 53 项均通过。下一步等 1b-Res 末批按同一批种子做配对复核。

## 2026-12-25 · Pure 1b-Res 接口与开训前验证

按[独立残差试验](docs/V76-Pure.md#1b-res冻结平地策略单独训练道路残差)，冻结 Pure 1a，零初始化末层。D250 固定球，`d=run/v76res-TRKQF2a7`。执行 `python rl/v76res_check.py "$d/probe"`，双步长 166,149 帧与 1a 一致，16 次动作探针均有运动响应。另用 `python rl/v76pure_road.py "$d/probe/ema.npy" "$d/zero-roads"` 对齐 1a 的 296 行道路记录。运行 `python rl/v76pure_train.py "$d/smoke" --road-from reference/rl-v76/pure/flat/ema.npy --residual --smoke`，独立流 9 通过 51 批短测。原生 124 项、RL 构建下 V7.6 相关 9 项、纯 PPO 29 项、Python 工具 53 项及接口自测均通过。正式运行删除 `--smoke`，改用 `"$d/road"`。

## 2026-12-25 · V7.6 Pure 1b-R 已完成，停止在固定球阶段

D250，种子 1661000000，流 0，`d=run/v76pure-r-WSiMaZqn`。执行 `python -u rl/v76pure_train.py "$d/road" --road-from reference/rl-v76/pure/flat/ema.npy --revised`。3,250 批含预热，共 19,968,000 拍，用时 1,018.57 秒，首次中断另计约 995 秒。前 3,133 批 40 个非计时字段、8 次权重和监控表完全复现。仅第 3,134 批改用双精度，概率比和 KL 均未放宽。

[复核报告](docs/V76-Pure-1b-R.md)和[末批归档](reference/rl-v76/pure/road-r/)。依次为 1 ms / 0.5 ms。EMA 四种摆盘平地各 69/69、标准档 20/20、再起步 6/6，3 m/s 十车速度 MAE 0.01902 / 0.01922 m/s，满足 ≤0.020。驻车仅 10/18、11/18，最大位移 24.82 / 23.42 mm，要求每车 <10 mm。静止时的零输出位置随构型偏移。水平盘通过 30 / 29，随动盘 29 / 30，均完赛 39/48，未满足每组通过 ≥31、完赛 ≥40。满转与相邻转向 960/960，运动档 3/4，飞智两种场地回放 2/2，纵推 0/4，12° 上坡没有一场在后 24 秒持续留在坡段。保留 1a 和原 1b。不回选、不加训，2a 因未放行未启动。未用公开及盲测清单。

从归档重跑的 296 行道路、1,312 行平地与驾驶逐场表都与首次末批复测逐字节一致。下次在 traybot 环境按[复现步骤](docs/V76-Pure-1b-R.md#复现)设置环境变量，执行 `d=$(mktemp -d run/v76pure-r-XXXXXXXX)` 和 `python rl/v76pure_road.py reference/rl-v76/pure/road-r/ema.npy "$d/roads" > "$d/roads.log" 2>&1`。

## 2026-12-25 · 1b-R 概率比精度检查

第一次执行正式训练时，第 3,134 批在更新前停止。前 3,133 批计时 995.01 秒。异常现场在 `run/v76pure-r-WSiMaZqn/interrupted/error.{json,npz,pt}`。种子 1661000000，第 62 组第 46 路第 67 拍（从零计），共模原始均值 10.65418，标准差 0.01248。原生与 GPU 单精度前向相差 1.91e-6。整批 6,144 拍有一拍概率比偏差 0.000287，超过 0.0002。双精度复算最大偏差 0.000044。

有限偏差超限时，对该路整批重新用双精度计算前向、概率比、损失和 KL。行为分布仍取采样值。双精度仍超限或出现非有限值即停。用保存的批次与优化器重做诊断更新，接受 4 步，分组 KL 最大 0.00465 以内，未将诊断权重带入训练。执行 `python -m unittest -v rl/test_v76pure*.py` 和 `PYTHONPATH=tools python -m unittest discover -v -s tests -p '*.py'`，25 和 53 项通过，包括 CUDA Graph 前后切换、真实分布不一致和 NaN 拦截。

中断点缺少完整仿真和随机数状态。从同一 1a、同一种子重新执行 `python -u rl/v76pure_train.py "$d/road" --road-from reference/rl-v76/pure/flat/ema.npy --revised`，其中 `d=run/v76pure-r-WSiMaZqn`。需核对中断前各检查点、逐批记录和最终双步长成绩。

## 2026-12-25 · Pure 1b-R 预检

在 `run/v76pure-r-WSiMaZqn` 复现 1b 双步长道路，296 行与归档完全一致。按[复核计划](docs/V76-Pure.md#1b-r一次固定预算的复核)执行 `python rl/v76pure_r_check.py "$d/probe"` 以及 `python rl/v76pure_train.py "$d/smoke" --road-from reference/rl-v76/pure/flat/ema.npy --smoke --revised`。流 9、种子 1651100000，前 50 批无物理终止，第 41～50 批各组 GAE 目标误差 RMS 为 2.52～4.42。最大起始概率比误差 2.20e-5 以内，上限 2e-4。第 51 批驻车 KL 0.00155。[原始检查表](reference/rl-v76/pure/road-r-check/)。65 组场地均可构建，接口自测、124 项 CTest、24 项纯 PPO 测试、53 项工具测试通过。下一步用同一入口去掉 `--smoke`，输出到 `"$d/road"`。

## 2026-12-25 · V7.6 Pure 1b 结束，未放行自由球

D250 固定球，种子 1661000000，流 0。在 `run/v76pure-kwf82uIM` 按[复现命令](docs/V76-Pure-1b.md#复现)跑满 3,250 批，含 50 批预热，共 19,968,000 拍、1,139.53 秒。[末批 EMA](reference/rl-v76/pure/road/ema.npy) 在 1 ms 和 0.5 ms 下水平盘通过 30/48、完赛 39/48，随动盘通过 29/48、完赛 40/48。两种摆盘均要求通过至少 31、完赛至少 40。水平盘救回混合路 035，无新增道路失分。纵推 0/4，前 200 ms 扰动缩小，后 600 ms 恢复变差。

两档四种摆盘平地各 69/69、标准档 20/20、再起步 6/6，运动档 3/4。驻车 16/18，630 和 680 mm 等线密度构型超 10 mm。高速 MAE 0.03418/0.03433 m/s 超过 0.020。极限转向通过 960/960，坡停专项 160 场中只有 80 场在后 24 秒持续留在坡段，12° 上坡 0/40。保留 1a，未校零、未补训、未触碰公开和盲测清单。2a 因底盘未达标暂停。

下一次在 traybot 环境按报告设置路径，执行 `d=$(mktemp -d run/v76pure-XXXXXXXX)` 和 `python rl/v76pure_road.py reference/rl-v76/pure/road/ema.npy "$d/roads" > "$d/roads.log" 2>&1`，对照 [1b 道路汇总](reference/rl-v76/pure/road/1b-roads.tsv)。

## 2026-12-25 · Pure 固定球道路对照

D250 1a 末批 EMA，`d=run/v76pure-kwf82uIM`。运行 `python rl/v76pure_road.py reference/rl-v76/pure/flat/ema.npy "$d/base"`，再用 `--mode extras` 单列转向和坡停。两步长水平和随动各 29/48，完赛 38/48，纵推 0/4。960 场满转与邻近转向通过。160 条 40 秒坡停中有 28 条在 16 秒前驶出坡面，另 4 条随后驶出，须单列。旧转向、道路专项和 53 项 Python 工具测试通过。

1b 训练第 500 批，1 ms，EMA 驻车从 18/18 降至 0/18，均跑满 128 秒，最大漂移 25.46 mm。过程结果在 `$d/road/batch-0500/monitor`。按原预算继续，末批复测同一清单。

## 2026-12-25 · Pure 1b 道路入口已验证

D250 固定球。按上次命令在 `run/v76pure-kwf82uIM` 复测 1a，双步长汇总逐字节相同。用 `python rl/v76pure_train.py "$d/smoke" --road-from reference/rl-v76/pure/flat/ema.npy --smoke` 验证[道路配置](docs/V76-Pure.md#1b-固定球道路设置)。流 9，种子 1651100000。前 50 批底盘和探索幅度逐位不变，换场后第 51 批接受一次更新，锁存组 KL 为 0.00186，上限 0.005。[短测结果](reference/rl-v76/pure/road-check/)。更新与采样测试 18 项、Python 工具测试 53 项均通过。接下来执行 `python -u rl/v76pure_train.py "$d/road" --road-from reference/rl-v76/pure/flat/ema.npy`。正式成绩待测。

## 2026-12-25 · V7.6 Pure 1a 通过，固定球平地

在 `run/v76pure-NpFzFqDa` 执行 `python -u rl/v76pure_train.py "$d/flat"` 和[双步长评测及归档命令](docs/V76-Pure-1a.md#成本和复现)。D250，流 0，种子 1660000000，6,500 批共 39,936,000 拍，训练和过程检查 845.87 秒。按第 6,500 批 [EMA](reference/rl-v76/pure/flat/ema.npy) 放行。两档四种摆盘各 69/69，驻车 18/18，最大净位移 2.80/2.52 mm，高速 MAE 0.01670/0.01670 m/s，再起步 6/6，标准档 20/20。运动档 3/4，90 秒录像末秒停车超限。旧 R 同入口对照每档救回 35 场，未新增失分。

训练中再起步任务未出现锁存后重启，关探索复测已覆盖。下一步 1b 保留有噪与无噪覆盖统计，先核对归档。按上文环境新建 `d=$(mktemp -d run/v76pure-XXXXXXXX)`，执行 `python rl/v76pure_eval.py reference/rl-v76/pure/flat "$d/flat-check" --full`，核对 [summary.tsv](reference/rl-v76/pure/flat/summary.tsv)。未训练 1b 和自由球阶段，未触碰公开和盲测清单。

## 2026-12-25 · V7.6 Pure 1a 入口集成

D250 固定球。按[复测步骤](docs/V76-Pure-Checks.md#复测)在 `run/v76pure-NpFzFqDa` 复现 check，四张表逐字节相同。运行 `python rl/v76pure_train.py "$d/integrated" --smoke`，流 9、种子 1650100000，51 批完成换场，驻车 KL 最大 0.00488，旧 R 高速 MAE 复现为 0.01460 m/s。[集成证据](reference/rl-v76/pure/integration/)。更新循环 3 项、采样 15 项及 Python 53 项通过。下一步在相同环境独立执行 `python rl/v76pure_train.py "$d/flat"`，流 0、种子 1660000000，预算 6,500 批。长训成绩待测。

## 2026-12-24 · V7.6 Pure 1a 下次开工顺序

已写入[正式训练主循环约定](docs/V76-Pure.md#正式训练主循环约定)。本次只更新文档。正式训练入口、跨批集成验证和 1a 长训尚未执行。

1. 在 `traybot` 环境按[复测步骤](docs/V76-Pure-Checks.md#复测)新建输出目录，运行 `CUBLAS_WORKSPACE_CONFIG=:4096:8 python rl/v76pure_check.py "$d/check"`，核对[探索压力测试](reference/rl-v76/pure/preflight/stress.tsv)与[单批更新](reference/rl-v76/pure/preflight/step.tsv)。
2. 接入正式训练主循环，先短测第 50 到 51 批换场、分路停更、有限超限时的 Adam 恢复、非有限异常停机及原始权重与 EMA 复测。验证后单独提交。
3. 另建目录，从随机初始化启动 D250 固定球 1a，流 0，48 路 × 128 拍，共 6,500 批。第 1,501 批起满难度，每 500 批对照两套权重的 18 构型驻车、反相急停、高速跟踪与分组 KL，重点看第 2,500 至 4,500 批。

## 2026-12-24 · 纯 PPO 开训前修订完成，停在 1a 之前

D250，1a 从随机权重开始，今天未正式训练。下一步先在 traybot 环境按[复测命令](docs/V76-Pure-Checks.md#复测)换空目录复现 `python rl/v76pure_check.py "$d/check"`，核对 [stress.tsv](reference/rl-v76/pure/preflight/stress.tsv)。正式 1a 训练入口尚需接入这次自检用的标准差、分组 KL 与覆盖统计，按[方案](docs/V76-Pure.md)用流 0，48 路 × 128 拍，6,500 批。不要直接运行旧 1a 脚本或加载 R 权重。手柄保留原始请求，跟踪奖励用因果整形参考。

课程流 9，执行 `python rl/v76pure_audit.py run/v76pure-TksO410h/final --cold-start`。2a 最低难度的 36 路扰动任务中，超出 0.4 m/s 的请求从 31 路降到 0，首发实际受推从 0 路升到 12 路。旧底盘和零输出托盘 240 路均在 16 秒内碰框，尚未验证学习后的稳球表现。[对照记录](docs/V76-Pure-Checks.md#自由球起步课程)。四套满难度清单共 960 路未变。训练侧 15 项、Python 53 项和受影响的 PureCourseV76 复测通过。

## 2026-12-24 · 纯 PPO 自由球奖励与受推驻车

D250，旧 R 和零输出托盘只做轨迹回算。两档步长加速及正反推六局均碰框，检查到首次终止。新增窗口 RMS、向外滚速、35 mm 以上平滑峰值代价，受推保留回位目标。随机初始种子 1650100000，执行 `python rl/v76pure_check.py run/v76pure-TksO410h/ball`，五阶段单步预检通过。原生 CTest 124/124，训练版 156/156，训练侧 13 项、Python 53 项、接口自测通过。脚本和手柄回放 54 条与原表逐字节相同，未做实体手柄测试。[奖励与证据](docs/V76-Pure-Checks.md#自由球奖励复核)。下一步检查 2a 最低难度。

## 2026-12-24 · 纯 PPO 驻车探索与更新复核

D250，随机初始权重种子 1650100000，课程流 9。在 traybot 环境按[复测命令](docs/V76-Pure-Checks.md#复测)执行 `python rl/v76pure_check.py run/v76pure-TksO410h/base`，旧单批表逐字节相同。修订后换用 `run/v76pure-TksO410h/wheel`。再起步恢复驾驶探索，纯驻车和受推驻车轮端标准差下界 0.010。三档压力下最终最大 KL 0.00488，低于 0.005。[实测表](reference/rl-v76/pure/preflight/stress.tsv)。训练侧 11 项和 Python 53 项通过。未正式训练。下一步核对自由球奖励和低速课程。

## 2026-12-24 · V7.6 纯 PPO 准备三　训练前自检完成

D250 双策略随机初始化，种子 1650100000，训练课程预检流 9。[检查报告](docs/V76-Pure-Checks.md)及 [逐项数据](reference/rl-v76/pure/check/)。旧 R 受推前已锁存，±0.45 N·s 推后 16 秒时 0/40 在原点 10 mm 内。冷启动 60 路驻车原噪声 0 路锁存，单独将驻车轮端探索缩至 1/16 后 49 路可锁存。托盘噪声不缩放。单批试更新并恢复，驻车 KL 最大 0.00349，底盘、托盘预警线分别为 0.005、0.01。冷启动联合批没有驾驶帧，未验证训练后的道路恢复。

在现有 traybot 环境执行 CUBLAS_WORKSPACE_CONFIG=:4096:8 PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python rl/v76pure_check.py run/v76pure-6zExE7XU/ready。复测换空目录。新增训练侧测试、Python 工具 53 项通过。未开始正式训练、未生成策略权重、未动默认控制器或公开与盲测清单。下一步若启动训练，按[纯 PPO 方案](docs/V76-Pure.md)从 1a 随机初始化开始，先核查当期策略实际覆盖、锁存后回位和驻车分组 KL。

## 2026-12-24 · V7.6 纯 PPO 准备二　场地、实际采样和输入对齐

[实测记录和命令](docs/V76-Pure-Checks.md)。D250 旧 R 原始网络仅作场地探针，航向记忆与偏航跟踪使用同一整形参考。流 9，训练清单不读取考试。双步长 54 条平地输入对照共 128,992 个完整策略窗逐项一致。新建五类训练场，固定球两个周期 307.2 万拍，自由球短测 24.576 万拍，临时水平盘未到达道路障碍。无新策略成绩。

在 run/v76pure-6zExE7XU 下执行 python rl/v76pure_audit.py "$d/course/checked"，补齐反相急停和光幕遮挡后执行 python rl/v76pure_audit.py "$d/course/gaps" --stages 1b 2a 2b。归档 reference/rl-v76/pure。原生及训练构建、CTest 124/124 和 156/156、Python 53 项、接口 smoke、机械设计 9 项及 77 组校核、SDL 虚拟手柄 4 项通过。未做真人实驾。下一步检查奖励、驻车和更新步幅。

## 2026-12-24 · V7.6 纯 PPO 准备一　确定训练与测试对应关系

[方案](docs/V76-Pure.md)列出五类场地、每项考试对应的训练事件、预算与阶段放行建议。D250 原始 R 末批滑动平均复测命令为 python rl/v76s_final.py reference/rl-v76/r-flat/ema.npy run/v76pure-6zExE7XU/plan/R --flat。双步长反相摆盘 60/69、驻车 0/18、再起步 0/6。沿用原种子和物理，未启动训练。下一步生成独立场地和采样清单，核对实际事件。

## 2026-12-24 · V7.6-Y 满转稳定性

在固定球 V 的统一航向参考上，增加重心载荷转移与纯滚动轮速修正。十构型运动档换向和持续转向 960/960，四档中间高度 384/384。双步长飞智驾驶场全程完赛，入坡邻域仍为 9/13，运动档长记录仍失分。四种平地各 69/69，驻车 18/18，原道路逐场未变。未冻结。

在 run/v76y-8WqJixG4 运行 python rl/v76y.py turn "$d/turn.npy"、python rl/v76y_eval.py "$d/turn.npy" "$d/turn-matrix" --full 和原平地道路测试。补测种子 0。原生 124、训练 155、Python 53 项及 smoke 通过。[报告](docs/V76Y.md)和 reference/rl-v76/y/turn 可复核。下一步延长坡道零指令观察，保留原 16 秒判分。

## 2026-12-24 · V7.6-Y 统一航向跟踪参考

D250 固定球，V 权重不变。飞智驾驶场两档从约 18 秒倾角越界改善到 127.92 秒完赛，运动档满转完赛从 20/40 提到 28/40 和 31/40。轻转向偏航 MAE 略增，原 48 场道路逐场不变，未放行自由球。高杆入弯仍会空转。

在 run/v76y-8WqJixG4 复现 V，并运行 python rl/v76y.py heading "$d/heading.npy"、python rl/v76y_eval.py "$d/heading.npy" "$d/heading-matrix" 和 v76s_final.py 两组复测。转向补测种子 0，开发路种子和原清单一致。原生 124、训练 155、Python 53 项及 smoke 通过。见[结果和复现步骤](docs/V76Y.md)及 reference/rl-v76/y。下一步按同表核对轮速偏离时的反馈。

## 2026-12-24 · 本轮训练和复核完成，保留 V 与 T，不放行自由球

[V7.6-V 结果与复现](docs/V76V.md)。固定球 D250，水平盘 35/48、随动盘 34/48，两档均完赛 41 场，纵推 0/4。四组平地 69/69，十车 3 m/s 速度 MAE 0.01545 / 0.01551 m/s。相对 1b 原道路没有新增失分，邻近速度丢 2 对。飞智驾驶场 T 跑满，V 约 18.3 秒倾角越界。未到门槛，不改默认控制器。

S 道路 PPO 1,228.8 万步，T～X 整局参数训练共 109,920 局。最后用种子 1520000000、1540000000 在 run/v76s-fv0FlBJw 运行 python rl/v76x.py "$u/xstart.npy" "$u/x" 和 python rl/v76x.py "$u/x/actor.npy" "$u/xp" --pulse。两次水平盘只过 31 场，保留失败表 reference/rl-v76/x。下次在新目录按报告复测 reference/rl-v76/v/best-v/actor.npy，先定位上台阶落地与受推相位。原生 124、训练 154、Python 53 项和 smoke 通过。未测自由球、公开与新盲测，未接实体手柄。

## 2026-12-24 · V7.6-W 短时记忆对照未改善

[分支对照](docs/V76V.md#w延迟反馈)。固定球 T，种子 1480000000、1500000000，各 110 批，水平和随动 1 ms 合用均 32/48、完赛 41、纵推 0。未进入半步长。原生 124、训练 154、Python 53 项和 smoke 全过。复测 python rl/v76v_compare.py "$u/wg/actor.npy" "$u/wp/actor.npy" "$u/wsum"，本次 run/v76s-fv0FlBJw。继续核对同一底座轮流训练跟速和推力的结果。

## 2026-12-24 · V7.6-V 水平 35、随动 34，双步长原清单没有新增失分

[完整仿真与复现](docs/V76V.md)。D250 固定球，种子 1400000000 和 1460000000 的阻力分支乘 1.25 配合 T。四组道路均完赛 41/48，纵推 0/4。共同通过速度 MAE 0.0229～0.0246 m/s，未到 0.020。两档四组平地各 69/69，驻车最大 0.312 / 0.476 mm，标准档全过，运动档 3/4。相邻速度 220 对新增 78、丢 2。飞智驾驶场 18.298 / 18.454 秒倾角越界，保留跑满的 T 对照。未冻结或进自由球。实际目录 run/v76s-fv0FlBJw，python rl/v76s_final.py "$u/vguard/1.25-1.00.npy" "$u/best-v" 以及 --flat，python rl/v76v_near.py "$u/best-v" "$u/near.tsv"。下一条复测命令见报告，权重 reference/rl-v76/v/best-v/actor.npy。

## 2026-12-24 · 纵推线性可达性与无推对照归档

[诊断与假设](docs/V76V.md#线性模型能做到多少)。python rl/v76_reach.py "$u/reach.tsv" 已在 run/v76s-fv0FlBJw 跑完。D250 四组线性参考值，20 ms 响应下分别为 0.0943、0.1213、0.1783、0.2113 m/s。通过正反推对称、零推和约束检查。reference/rl-v76/limits 保存结果及 32 对真实仿真受推对照。不能用作通过或不可达证明。

## 2026-12-24 · V7.6-V 力与力矩估计接口复核通过

[实测诊断](docs/V76V.md)。固定球 T 在 045 受推后 187 ms 用尽速度误差预算。V 分别训练阻力和推力响应，种子 1400000000 与 1420000000。原生 124/124，训练 154/154，Python 53/53 与 smoke 通过。run/v76s-fv0FlBJw 内用 python rl/v76v_report.py "$u" joint tx up2 vp 核对有推与无推，下一步复测组合与新增失分。

## 2026-12-24 · V7.6-U 四次训练结束，仍保留 T

[原始得失](docs/V76T.md#u短时冲击反馈)。固定球 1 ms 水平盘，单轮和纵向两组各 33/48，追加后各 32/48。完赛均 41/48，最小冲量误差 0.1172，最重退到 0.2941 m/s。没有进入半步长。run/v76s-fv0FlBJw 的 ue2 用 python rl/v76u_screen.py "$u/ue2/actor.npy" "$u/check-ue2.tsv" 逐字节复现。后续分开估计持续阻力与瞬时扰动。

## 2026-12-24 · V7.6-U 瞬态反馈自测及纵向复测

固定球，基于 T 追加两组各 13 项的瞬态反馈。零输出对齐、镜像及隔离、原生 124 项、训练 154 项、Python 53 项和 smoke 通过。run/v76s-fv0FlBJw 下用 python rl/v76u.py "$u/combined.npy" "$u/up" --pulse 和 python rl/v76u_refine.py "$u/up/actor.npy" "$u/up2"。种子 1300000000、1320000000。水平盘 1 ms 从 33 变为 32/48，纵推最低 0.1172 m/s，未达 0.10。保留 T，对照单轮冲击和纵向响应。

## 2026-12-24 · V7.6-T 道路通过 32～33，完赛 41

[组合试验](docs/V76T.md)。D250 固定球，水平 / 随动两档共 192 场道路。相对 1b 主步长只增不减，半步长水平盘丢了凹坑 004。受推 0/4，未达 35/48、完赛 42、受推 1。平地四组均全过，运动档仍 3/4。运行 python rl/v76t_compare.py "$u" 和 python rl/v76s_final.py "$u/combined.npy" "$u/joint" 及 --flat。原始 run/v76s-fv0FlBJw，复测权重 reference/rl-v76/t/joint/actor.npy。种子和配对表见报告。继续检查瞬态响应。

## 2026-12-24 · V7.6-T 反馈接口与整局训练自测通过

[接口](docs/V76T.md)。D250 固定球，独立训练共模与差模 13 项系数。原生 CTest 124/124，训练 CTest 154/154，Python 53/53，smoke 通过。输出 run/v76s-fv0FlBJw，复测 python rl/test_v76t.py。下一步合并反馈，复核水平盘、随动盘及原平地表，不改默认控制器。

## 2026-12-24 · V7.6-S 道路完成，保留平地底座

[实测](docs/V76S.md#道路末批结果)。D250 固定球，960000000，2,000 批。两档水平 / 随动均通过 29/48，完赛 38 / 39，纵向冲量 0/4，未达 35 / 42 / 1。四种摆盘平地各 69/69，驻车 18/18，3 m/s 均值 0.01545 / 0.01551。未放行自由球。

实测目录 run/v76s-fv0FlBJw，运行 python rl/v76s_final.py "$u/road/actor.npy" "$u/final" 后加 --flat，归档在 reference/rl-v76/s-road。换目录后按报告复测。下一步对照整局反馈训练。

## 2026-12-24 · V7.6-S 道路预热及受保护权重核对通过

[训练方法](docs/V76S.md#道路训练)。固定球 D250，训练、预热和验证种子 960000000、980000000、1000000000。前 50 批策略权重逐字节不变，C++ 采样和 PyTorch 对照通过。第 500 批水平盘开发道路从 27/48 变为 29/48，完赛从 37 到 38，纵向受推 0/4。水平平地 69/69，反相急停 13/13，驻车 18/18，3 m/s 十车均值 0.01374 m/s。原生 CTest 124/124、训练构建 153/153、工具 53/53 和 smoke 通过。

本次运行 `u=run/v76s-fv0FlBJw`，`python rl/v76s_road.py "$u/road" --pause`，预热后 `touch "$u/road/continue"`。下一条检查命令 `python rl/v76s_eval.py "$u" 1000`。未进入自由球。

## 2026-12-24 · V7.6-S 双步长固定球平地放行，转入道路

[复测与结论](docs/V76S.md)。从 R 末批出发，驻车位移列反号，六帧托盘俯仰角速度列乘 0.5。两档步长四组盘面各过 69/69，18 构型驻车最大 0.305 / 0.467 mm。十车 3 m/s 评分窗均值 0.01458 / 0.01464 m/s，起步和 2～11 秒均快于 1b。标准档 20/20，运动档 3/4，飞智驾驶场半步长在 87.84 秒越界。平地为权重调整，未另训或释放球。

本次 `u=run/v76s-fv0FlBJw`，R 反相急停分段表逐字节复现。运行 `python rl/v76s.py "$u/train"`、`python rl/v76r.py "$u/gate" --evaluate "$u/train/ema.npy"` 和 `python rl/v76r_review.py "$u"`，1,312 场。548 条探针对照复现，Python 工具 53/53。下次从新目录按报告命令复测。道路训练继续使用固定球，开发道路目标为通过至少 35、完赛 42、纵向冲量至少 1 场。

## 2026-12-24 · V7.6-R 跟速改善，驻车及反相急停未过，停止在平地

[结论与复现](docs/V76R.md) · [权重和逐场表](reference/rl-v76/r-flat/)。D250 8/4 N·m，固定球、可动云台，种子 940000000。6,500 批共 39,936,000 步，采样与更新约 1,057 秒。末批按约定使用驻车共模补偿。1 ms / 0.5 ms 水平、脉冲和随动均为 69/69，3 m/s 十构型测速 MAE 为 0.0146 / 0.0147 m/s，目标 ≤0.020。起步和 2～11 秒跟速都优于 1b。两档反相摆盘只有 60/69，九场急停倾角越界。驻车 0/18，最差 17.95 / 16.86 m，门槛 10 mm。标准档 19/20，停车再起步 3/6。未训练道路、未释放小球，未跑公开或盲测，继续保留 1b。

第 3,500 批后发现驻车位移反馈放大初始偏差。末批反转位移输入的诊断副本两档驻车均过 18/18，最大 0.255 / 0.434 mm，标准档和再起步全过，反相急停仍失败。没有替换权重、改变门槛或回选检查点。建议分别查驻车位移响应与反相急停的制动时序。

本次 `u=run/v76r-QMg4pNAE`，执行 `python rl/v76r.py "$u/gate" --evaluate "$u/train/ema.npy"`、`python rl/v76r_review.py "$u"` 及 `python rl/v76r_park.py "$u/train/ema.npy" "$u/flip" --regression`。1,312 条正式记录及 656 条诊断已核对，SHA256SUMS 校验通过。原生 CTest 124/124、训练构建 152/152、工具 53/53、接口 smoke 通过。下次在新目录执行 `python rl/v76r_park.py reference/rl-v76/r-flat/ema.npy "$u/brake.tsv" --brake`，与归档 brake.tsv 比对。

## 2026-12-24 · V7.6-R 中途发现驻车位移反馈放大慢漂

第 3,500、4,500 批水平盘 69/69，驻车分别只过 1、0 场。保持同一模型和 1 ms 步长，给输出做共模补偿后，再在内存副本屏蔽位移输入，两批各过 18/18。分别见[逐车记录](docs/V76R.md#为什么要测满-128-秒)。固定球训练继续到预定末批，消融不用于选优。工具测试 53/53。

本次 `u=run/v76r-QMg4pNAE`，执行 `python rl/v76r_park.py "$u/train/actor-3500.npy" "$u/park-3500.tsv"`，4,500 批同法。下一步用 `python rl/v76r_park.py "$u/train/ema.npy" "$u/park-6500.tsv"` 复核，按未屏蔽输入的完整模型做双步长判定。

## 2026-12-24 · V7.6-R 固定球底盘从零重练，接口和短测通过

[复测及放行条件](docs/V76R.md)。D250 8/4 N·m，种子 940000000，10 路驻车和 38 路行驶，随机初始化。只在锁存后扣除当前构型的静止共模输出，不改首层。旧 1c 的分段速度表逐字节复现。第 200 批五项 10 秒探针均完赛。第 500 批水平盘 53/69，全部完赛，18 种构型驻车均通过。3 m/s 评分窗十车均值 0.1971 m/s，全速课程还未开始。此时静止处轮速增量对俯仰的局部斜率变化不超过 0.00034%。原生 CTest 124/124、训练构建 152/152、Python 工具 53/53、接口 smoke 通过。

本次 `u=run/v76r-QMg4pNAE`。已运行 `python rl/test_v76r.py` 和 `python rl/v76r.py "$u/train" --pause`，200 批短测后 `touch "$u/train/continue"`。用 `python rl/v76r_review.py "$u" --batch 500` 看进度。第 6,500 批用 `python rl/v76r.py "$u/gate" --evaluate "$u/train/ema.npy"` 后运行 `python rl/v76r_review.py "$u"`。平地过线前不训练道路，不释放小球。

## 2026-12-24 · V7.6-1c 未过固定球底盘门槛，暂停第 2 阶段

[结论与复测](docs/V761C.md) · [归档](reference/rl-v76/1c/)。D250 8/4 N·m，训练种子 860000000，从 1b 标定版权重续训 2,000 批，采样和更新合计约 679 秒。末批一次标定后，1 ms、0.5 ms 水平盘均过 31/48，随动盘 29/48，均完赛 41 场。门槛为 35、42。纵向冲量 0/4，目标至少 1 场。3 m/s 主步长十构型评分窗均值从 0.0520 降至 0.0396 m/s，未达 0.020，起步至 11 秒反从 0.0849 升至 0.0971。飞智驾驶场两档跑满。无实体手柄、自由球或盲测结果。

标定前两档驻车均站满 18 场，16 场过线。标定后均过 11/18，6 种高杆构型倾角越界，880 mm 固定质量抖动超限，随动盘平地 68/69。1030 mm 固定质量在 17.401 秒越界，已复现轨迹。静止零偏减小的同时改变了局部反馈斜率。保留 1b 对照，1c 权重只用于诊断。下一步先限制驻车列改变量并核对局部斜率，另查加速全过程。未回选、未开第 2 阶段。

本次 `u=run/v761c-o44B0xG4`。运行 `python rl/v761_eval.py "$u/train/ema.npy" "$u/gate"`，复制同一份 ema.npy 到 gate 后运行 `python rl/v761c_eval.py "$u/gate" "$u/road"`、`python rl/v761b_review.py "$u"`、`python rl/v761c_windows.py "$u/gate/actor.npy" "$u/windows.tsv"` 以及报告中的分段和驻车诊断。复测从新目录运行 `python rl/v761_eval.py reference/rl-v76/1c/ema.npy "$u/gate"`，再用 `python rl/v761c_park.py "$u/gate" "$u/park"`。原生 CTest 124/124、训练构建 151/151、工具 53/53、接口 smoke 通过。

## 2026-12-24 · V7.6-1c 双步长对照和分段诊断就绪

[复测方法](docs/V761C.md)。1b 对照完整重放，120 条相邻速度和 16 组纵向受推诊断逐字节相同。以两份相同的 1b 成绩核对统计脚本，四组结果配对一致。原生 124/124、训练构建 151/151、工具 53/53、接口 smoke 均通过。第 500 批水平盘 30/48，完赛 39/48，平地 69/69，驻车 18/18。3 m/s 十构型平均 0.0553 m/s，未到 0.020。受推 0/4，保留训练预算和末批选择规则。检查点命令为 `python rl/v761b_eval.py "$u/train" "$u/monitor" --batch 500`，首次诊断为 `python rl/v761c_windows.py "$u/train/actor-500.npy" "$u/testwindows.tsv"`，目录 `run/v761c-o44B0xG4`。末批再用 `python rl/v761c_eval.py "$u/gate" "$u/road"` 核对正式结果。

## 2026-12-24 · V7.6-1c 固定球底盘通过奖励和预热检查

保留 1b，按[追加计划](docs/V761C.md)暂缓第 2 阶段。用归档 ema 和 actor 复现 1b 两张逐场表，共 1,312 + 880 场逐字节一致。新课程 48 路、12 路平地保护。训练种子 860000000。13 项奖励检查、四项相关 CTest、接口 smoke 和 53 项 Python 工具测试通过。固定探针预热加练前后整体解释方差 0.593 → 0.774，受推 0.269 → 0.671。失稳前半秒预测误差 33.22 → 16.83 分，仍高估 7.24 分。第 50 批权重与 1b 逐字节一致，平地 69/69、驻车 18/18、水平盘 30/48。

本次目录 `u=run/v761c-o44B0xG4`，执行 `python rl/test_v761c.py "$u/sanity.tsv"`、`python rl/v761c.py "$u/train" --pause`，预热后用 `touch "$u/train/continue"` 恢复。复测用新目录执行 `python rl/v761c.py "$u/train" --steps 50`。按预定 2,000 批结束后复测双步长。

## 2026-12-24 · V7.6-1b 固定球道路复测完成，冻结底盘供第 2 阶段使用

[报告与复测命令](docs/V761B.md) · [权重、逐场表与失败片段](reference/rl-v76/1b/)。D250，轮端 8 N·m，云台 4 N·m，单种子 790000000，48 路 × 128 拍 × 2,000 批，采样与更新约 780 秒。用末批指数平均权重标定一次，选定 `actor.npy`，SHA256 前 12 位 `879acab10bae`。1 ms / 0.5 ms 水平盘开发道路 30/48、31/48，均完赛 40 场。随动盘 29/48、30/48，分别完赛 39、40 场。四组均较 1a 净增 3 场，没有原通过项转失败。四种盘面平地各 69/69，驻车 18/18，最差 0.67 / 1.05 mm，标准 20/20，运动 3/4。飞智驾驶场倾角越界。

纵向冲量两档仍 0/4，受推后 177～254 ms 已耗尽整窗速度误差额度，前 800 ms 无轮端饱和。随动盘 015 主步长触地，029 跟速失分。另测相邻速度 120 次，保留原判。固定球只验证底盘运动，自由球 M3、公开道路和独立盲测均未做。下一步用冻结底盘训练托盘，优先核对自由球平地门槛。

本次 `u=run/v761b-BirAfjx4`。预热后继续原进程，执行 `python rl/v761_eval.py "$u/final/ema.npy" "$u/gate"`，把同一份 ema.npy 放入 gate 后运行 `python rl/v761b_eval.py "$u/gate" "$u/road"`、`python rl/v761b_review.py "$u"`、`python rl/v761b_push.py "$u/gate/actor.npy" "$u/push.tsv"`、`python rl/v761b_edges.py "$u/road" "$u/gate"`。原生 CTest 124/124，训练构建 150/150，Python 工具 53/53，接口 smoke 通过。复测用报告中的新目录和环境，先执行 `python rl/v761_eval.py reference/rl-v76/1b/ema.npy "$u/gate"` 并核对标定权重。

## 2026-12-24 · V7.6-1b 道路入口与价值预热

[训练约定与诊断](docs/V761B.md)。复现 1a 全部 1,312 行及标定权重。D250 固定球，种子 790000000。三项 CTest 通过，十条同场轨迹在训练与评测入口的速度和偏航逐拍相同。第一次价值预热在失稳前半秒平均误差达 53.02 分，停止解冻。五组路段和同批价值回归将误差降至 22.40 分，仍高估 10.86 分。前 50 批 Actor 权重和标准差不变，第 51 批恢复学习。用 `python rl/v761b_train.py "$u/final" --pause` 和 `touch "$u/final/continue"`，记录在 `run/v761b-BirAfjx4/`。单独复现预热用 `python rl/v761b_train.py "$u/warm" --steps 50`。按 2000 批末批标定后再决定能否冻结。

## 2026-12-24 · V7.6-1a 固定球平地门槛通过

D250 固定球，轮端 8 N·m，云台 4 N·m，单种子 770000000 从零训练 6500 批，39,936,000 步。采样和更新合计约 731 秒。[报告与命令](docs/V761.md) · [归档](reference/rl-v76/1a/) · [下一阶段](docs/V76-Plan.md)。1 ms / 0.5 ms 水平、独立脉冲、随动、反相四组各过 69/69。128 秒驻车两档均 18/18，标定后最差净位移 1.08 / 1.55 mm，末 24 秒关节俯仰标准差均低于 0.001°。标准档 20/20、再起步 6/6。固定球没有验证自由球 M3。

运动档 3/4，90 秒实录到 88.86 秒才持续松杆，末秒绝对车速均值 1.340 / 1.338 m/s，高于 0.05。追加零指令后 90.994 秒才持续低于门槛，原判不变。飞智平地 127.92 秒通过，原驾驶场坡道侧缘在 19.229 / 19.2225 秒倾角越界。原生 CTest 124/124，训练构建 149/149，Python 工具 53/53，接口 smoke 通过。完整曲线与失败片段见 `run/v761a-Rv6i0ccw/`。

本次执行 `python rl/v761_train.py "$u/seed" --steps 6500 --pause`，200 批检查后继续同一进程，随后执行 `python rl/v761_eval.py "$u/seed/ema.npy" "$u/gate"` 及 `python rl/v761_review.py "$u/seed" "$u/gate"`，尾段诊断后单独补跑，已合入复测脚本。复测先按报告设置环境和新目录，执行 `python rl/v761_eval.py reference/rl-v76/1a/ema.npy "$u/gate"`，核对标定输出。1b 道路训练未启动，下一步从标定版 `actor.npy` 转道路，先预热 Critic 50 批。保持本阶段固定球对照，暂不训练托盘。

## 2026-12-24 · V7.6-1a 固定球复测入口就绪

[评测口径](docs/V761.md)。同一份 200 批权重下，双步长四路实发力矩逐拍对齐独立探针，运动三项 MAE 与轨迹重算一致。原生 CTest 124/124、训练 CTest 149/149、Python 工具 53/53 和接口 smoke 通过。补测飞智驾驶场和 48 个摆盘脉冲后，专项 CTest 再次通过。200 批驾驶场半步长试跑倾角越界，保留在 `run/v761a-Rv6i0ccw/check/`，不据此回选。下一步用 `python rl/v761_eval.py "$u/seed/ema.npy" "$u/gate"` 对第 6500 批做一次标定和双步长对照。

## 2026-12-24 · V7.6-1a 并行采样与 200 批短测通过

D250 固定球，单种子 770000000。复现 V7.6-0 三表完全一致。新增 48 环境跨批连续性、时间截断、动作一致性测试，`ctest --test-dir build-rl -R 'SplitV76|ChassisV761' --output-on-failure` 通过 2/2。第 200 批关探索的五项探针均跑满，直行 0.283 m/s、转向 ±0.291 rad/s，2° 摆盘下最大车身倾角 0.697°。[结果和命令](docs/V761.md)。`run/v761a-Rv6i0ccw/seed` 留有第 1 批越界样本及训练曲线，已在同一进程继续平地训练。短测可用 `python rl/v761_train.py "$u/short" --steps 200`，完整门控待末批标定后复测。

## 2026-12-24 · V7.6-0 双策略接口与反作用标定完成

[结果与复测命令](docs/V76-0.md) · [三张原始表](reference/rl-v76/phase0/) · [下一阶段](docs/V76-Plan.md)。D250，轮端 8 N·m、云台 4 N·m，1 ms 和 0.5 ms。底盘 134 维、托盘 200 维。两路 C++ 与 PyTorch 推理最大差 2.09×10⁻⁷。已检查零指令慢记忆门控、同拍轮速增量、分路裁剪共用优势，以及两次转道路前 50 批冻结 Actor、恢复时学习率取平地初值 1/3 的接口。预热效果和 KL 控制尚无训练证据。

种子 760000000～760000002，另用已揭晓的 005、015、017 核对冻结 F 的冲击范围。无主动平衡的固定球车在 ±12°、1.2 秒俯仰脉冲下，1.252 / 1.251 秒倾角越界。48 次扫幅有 6 次越界。固定球与自由球成对轨迹及失败片段保留在 `run/v76-0-7rrW6Y5I/final/`。原生 CTest 124/124，训练构建 148/148，Python 工具 53/53，第二次运行三张表逐字节相同，V7.5 归档校验通过。

在 traybot 环境执行 `ctest --test-dir build-rl -R 'FixedBall|SplitV76' --output-on-failure`，再按报告运行 `python rl/v76_check.py "$u/data"` 并使用新目录。这次止于 V7.6-0。1a 尚未启动，下一步接入定步长并行采样与 Critic，先做单种子 200 批短测。从水平和小幅摆动开始，阶段末按双步长平地及驻车条件放行。

## 2026-12-24 · V7.6-0 固定球训练模型

新增 `Fixture::FixedBall` 和专用 `Stage::ChassisTraining`，只固定球，仍有四个驱动轴。M3/M4 拒绝这套模型。D250 十构型的中立位质量、质心和刚性同运动惯量核对通过，关节对角惯量差每轴 0.0013475 kg·m²（误差 < 1e-12）。覆盖八种道路生成、冲量、双步长扫描与复位、固定球倾倒、自由球碰框和落球。未训练。

在 `run/v76-0-7rrW6Y5I/` 记录 `cmake --build build --parallel`、`ctest --test-dir build --output-on-failure -j6`（123/123）、`python -m unittest -v test_design`（9/9）、`python tools/check_hardware.py --out run/v76-0-7rrW6Y5I/hardware`（77 组）及 README 接口自测。复测用 `ctest --test-dir build -R FixedBall --output-on-failure`。接下来验证策略隔离、同拍前馈和云台反作用。

## 2026-12-24 · V7.6 分阶段训练方案，尚未开训

[分阶段训练计划](docs/V76-Plan.md)已写入路线图。第一阶段仅固定盘心球，云台保持可动，底盘在平地和道路上练习抗扰。现有 M1 同时锁盘固球，不能直接复用。底盘全程不读光幕，冻结前配对检查水平和活动托盘下的运动成绩及云台余量。释放自由球后只训练托盘，使用底盘同拍限幅后的共模与差模轮速增量做前馈，最后另做等预算联合微调对照。

复算了 `reference/rl-v75e/e4/` 下 005、015、017 三段仿真记录。每段 240 个采样点，至少一轴云台实发力矩达到 2 N·m 的比例分别为 17.9%、20.8%、14.6%。这三段都是高速单轮冲击。日常摆盘幅度、频率和采样比例留待 V7.6-0 按工况标定。

复核了观测、轮速接口、驻车标定和固定球模型的源码。初拟平地底盘 6,500 批、道路底盘 2,000 批、托盘 4,500 批。两条对照分支各 3,000 批。扩种子与替换基线分开判断，F 的 32 场仍逐项核对。已按机械参数复算中立位刚接球每轴增加的惯量为 0.0013475 kg·m²，质量矩阵实测留到 V7.6-0。

本次只规划，没改仿真模型、控制器或训练器。V7.6 尚无训练种子、权重和实测指标。启动后先按 V7.6-0 核对训练专用模型的质量、惯量、云台反作用和观测隔离，再做单种子短测。当前可复现基线用 `sha256sum -c --quiet reference/v75-archive.sha256`。

## 2026-12-24 · V7.5 收尾与数据整理

D250，F3 的 D、E 种子 650000000、680000000，`features=3939`。`u=run/close75-XDqMoh53`，执行 `python rl/test_v75f.py`、`python rl/v75f_verify.py "$u/check" freeze`、`python rl/v75f.py "$u/replay" dev near --scale 1.5 --turn`。两档原速 32/48、完赛 41/48，变速 40/72 和 38/72，四份表与归档逐字节相同。追加道路只用已揭晓的逐场成绩重算配对表，未重跑或调参。未做公开或最终盲测，运动档、纵向冲量、驾驶场问题仍在。[各版取舍与复测](docs/V75-Summary.md)。

核对 725 份 Git 导出文件。12 个工作目录已[压缩并验收](docs/Restore.md#v75-local)，净释放 197.06 MiB，历史命令中的原目录可从本机归档恢复。换机复核先运行 `sha256sum -c --quiet reference/v75-archive.sha256`。

## 2026-12-24 · V7.5-F4 新道路逐场复核

D250 8/4 N·m，F3 融合 D、E 的冻结权重，训练种子 650000000、680000000，features=3939。两档开发道路 32/48、完赛 41，变速 40/72、38/72，追加道路 64/96、63/96。三组均未丢 D 已通过项，也未新增提前终止。对 E 仍丢 6 次变速通过和同一条新道路 045 的两档通过。纵向受推速度 MAE 约 0.116 m/s，超过 0.10。运动档 0/4，驾驶场碰框。详见 [报告](docs/V75F.md) 与 [配对表](reference/rl-v75f/f4/matched.tsv)。保留候选和对照，未换默认、未扩种子、未跑正式公开或盲测。

`u=run/v75f-cfEWFgw8`，先后执行 `python rl/v75f_verify.py "$u/f4" latency`、`python rl/v75f_verify.py "$u/f4" roads` 和 `python rl/v75f_report.py "$u/f4"`。新道路种子 710000000～710000095 已揭晓。复建系数、清单、得失表和均值表逐字节一致。Python 53 项和 Ruff 通过。复现先用 `python rl/test_v75f.py`，新目录的完整命令见报告末尾。后续若继续，优先另取开发种子核对纵向冲量和主动加减速。

## 2026-12-24 · V7.5-F3 急转回放复核并冻结候选

D250，`u=run/v75f-cfEWFgw8`，`python rl/v75f_flat.py "$u/f3" 1.5 --turn` 和 `python rl/v75f.py "$u/f3" dev near --scale 1.5 --turn`。两档原速 32/48，完赛 41，标准 20/20，运动档 4 场全部完赛但零通过。原生 CTest 120/120、build-rl 143/143、Python 53/53、接口自测通过。执行 `python rl/v75f_verify.py "$u/f4" freeze extra`，冻结 [F3 配置和清单](reference/rl-v75f/f3/)，18 种驻车两档均过，再起步 12/12，扩展 130/130。下一步 `python rl/v75f_verify.py "$u/f4" roads`，一次性配对检查，不用于调参。

## 2026-12-24 · V7.5-F2 双步长原速保住两版全部通过场次

D250、D/E 冻结。`u=run/v75f-cfEWFgw8`，`python rl/v75f.py "$u/f2" dev near --scale 1.5`，`python rl/v75f_flat.py "$u/f2" 1.5`。两档 32/48、完赛 41/48，变速 78/144，丢 D 0、丢 E 6。主步长运动档 25.648 秒碰框。重建 build-rl 后 ServoV75F、Python 53 项、接口自测通过。见 [F2](docs/V75F.md)。下一步先复跑运动档，再比较强转向时的策略切换。

## 2026-12-24 · V7.5-F1 可重复触发的双策略融合

D250、冻结 D 650000000 和 E 680000000。`u=run/v75f-cfEWFgw8`，`python rl/v75f.py "$u/f1" dev near`，平地由 `python "$u/flat.py" "$u/f1"` 复测，等价入口见 [F1](docs/V75F.md)。双步长过 31、32 场，均完赛 41 场。原速未丢 D 已过的 30 场，变速有两次偏航失分、一次相对 E 新增碰框。原生 120/120、训练版 143/143、Python 53/53、接口 smoke 通过。下一步分开验证单轮冲击和持续负载，复现用 `python rl/test_v75f.py`。

## 2026-12-24 · V7.5-F0 固定逐场基线

D250，8/4 N·m。`u=run/v75f-cfEWFgw8`，`python rl/v75e_review.py "$u/review"` 和 `python rl/v75f_eval.py "$u/f0"`。复现 D、E 的全部道路评分，两档各有 32 场至少通过一次，41 场至少一方完赛。12 条速度扰动对照另计，E 对 D 新过 20 次、丢 18 次。Python 53 项通过。见 [F0](docs/V75F.md)。下一步核对融合两端、重复触发和镜像。

## 2026-12-24 · V7.5-E4 单种子结论

D250、8/4 N·m、种子 680000000。在 `u=run/v75e-dQMCAK8J` 下执行 `python rl/v75e_recovery.py "$u/recovery"`、`python rl/v75e_eval.py "$u/recovery" "$u/eval4"`、`python rl/v75e_review.py "$u/review"` 和 `python rl/test_v75e.py "$u/recovery/actor.npy" "$u/latency4.tsv"`。共 1,536 万步，724.12 秒。冻结权重和逐场表在 `reference/rl-v75e/e4/`。

[报告和复测命令](docs/V75E.md)。主步长与半步长均完赛 41/48、通过 30/48，相对 D 多完赛三场，通过数无净增。平地门槛、标准档和 18 构型驻车保住，运动档 0/4，纵向冲量 0/4，飞智驾驶场 17.64 秒倾角越界。共同通过道路跟速和稳球退步。原生 CTest 120/120，训练版 142/142，Python 53/53，接口 smoke 通过。保留 D，不发布 E 为替代策略，不扩种子或上公开和盲测。下一条复现命令用新目录执行 `python rl/v75e_review.py "$u/review"`。后续优先核对受推前后首 200 ms 轮端与盘面响应。

## 2026-12-24 · V7.5-E3

`python rl/test_v75e_course.py "$u/course.tsv"` 复跑两次一致，核对全部课程配置和两组实际轨迹。每 48 路保留 4 条专用运动档和 8 条轮换平地，训练冲量时刻随机化，两组实测各 14 次。重测 E1 等价与动作探针一致。[采样证据](reference/rl-v75e/course.tsv)。下一步 `python rl/v75e_recovery.py "$u/recovery"`，单种子 680000000，不用小试权重。

## 2026-12-24 · V7.5-E2

`python rl/v75e_train.py "$u/pilot"`，`python rl/v75e_eval.py "$u/pilot" "$u/eval2"`。种子 650000000，末批策略双步长均过 28/48，完赛 37 场，比 D 少过 2 场。平地门槛通过，运动档长回放提前碰框。见[小试结果](docs/V75E.md)。下一条命令 `python rl/test_v75e_course.py "$u/course.tsv"` 核对专项训练分布。

## 2026-12-24 · V7.5-E1

`python rl/test_v75e.py "$u/e1"` 和 `python rl/test_v75e.py zero "$u/e1/latency.tsv"` 通过。冻结 V7.5.3，新增四路目标修正，关探索、零输出时双步长道路和手柄轨迹一致。CPU 0 推理 P99 21.58 µs，完整决策 24.11 µs。[动作权限测试](docs/V75E.md)。原生 120/120、训练版 142/142、Python 53/53 和 smoke 通过。下一步在 D 的同批训练清单上跑 576 批，仅评最后的平均权重。

## 2026-12-24 · V7.5-E0

在 `run/v75e-dQMCAK8J` 下重新运行 `python rl/v75d_eval.py reference/rl-v75d "$u/base"` 和 `python rl/v75e_memory.py "$u/e0"`。D 的平地、道路配对、驾驶与分段诊断表完全复现。[四组对照](docs/V75E.md)只保留主动转弯时加快横移记忆衰减，双步长道路均过 30/48，标准档偏航误差从 0.00758 降至 0.00650 rad/s。速度衰减得到 29/48 和 31/48，不采用。下一步验证非线性修正的动作权限和零输出。

## 2026-12-24 · V7.5-D 失败复盘

`python rl/v75d_probe.py run/v75d-WhCvL9NN/probeD`。七组双步长道路共 672 场，运动档长回放 14 次。拿掉速度漏积分，035 两档跟速都恢复，但主步长另掉 004 和 018。去掉航向与横移估计后通过数降至 27/48、28/48。完整模型运动档新增一次碰框，其他组仍全部超标。训练权重和成绩保持不变。见[结论和复测命令](docs/V75D.md)。下一条复现命令为 `python rl/v75d_eval.py reference/rl-v75d "$u/evalD"`，先按报告准备新目录。下一步优先区分持续坡阻和短时受推，检验冲量后 0.2～0.8 秒的恢复与运动档碰框，暂不启动多种子、公开 352 场或盲测。

## 2026-12-24 · V7.5-D4 开发复测

`python rl/v75d_eval.py run/v75d-WhCvL9NN/train run/v75d-WhCvL9NN/evalD`。两档步长均通过 M3 30/30、急停 13/13、S 弯 26/26、标准档 20/20 和十构型驻车。开发道路从 27/48、29/48 到 30/48、30/48，完赛均为 38 场。共同通过场次跟速改善，偏航略差。两档都丢了混合路 035，主步长运动档长回放新增 40.894 秒碰框。见[报告](docs/V75D.md)。下一步拆分速度积分与短时滤波并复跑，暂不扩种子。

## 2026-12-24 · V7.5-D4 冻结末批

运行 `python rl/v75d_train.py run/v75d-WhCvL9NN/train`。D250，种子 650000000，1,200 批 7,372,800 步，耗时 410.86 秒。核对全部批次的有限值、种子分配、预热零输出、冻结参数和末批 EMA 一致。见[归档](reference/rl-v75d/config.json)与[训练说明](docs/V75D.md)。下一步 `python rl/v75d_eval.py reference/rl-v75d "$u/evalD"`，使用空的新路径，与 V7.5.3 配对，评测前未使用道路成绩选模。

## 2026-12-24 · V7.5-D2/D3 课程与驻车保护

在训练环境运行 `python rl/test_v75d_course.py run/v75d-WhCvL9NN/noise.tsv`，核对 9 秒截断自举、道路横移与速度奖励方向。三档探索的首局终止均为道路 11/36，平地 0/12。非零新增权重下两种步长的十构型冷启动驻车与 V7.5.3 一致。[配置与记录](docs/V75D.md)。原生 build 测试 120/120，build-rl 142/142。下一步用种子 650000000 跑 `python rl/v75d_train.py "$out/train"`，只评末批 EMA。

## 2026-12-24 · V7.5-D1 观测与推理

D250 世界系伺服，特征标志 99，基于 V7.5.3 驻车标定版，未替换默认控制器。新增 8 路因果输入和零初始化的首层权重，见 [D1](docs/V75D.md)。在训练环境执行 `python rl/test_v75d.py`，零增量与原生采样和双步长评测一致，随机非零增量的镜像和推理核对通过。另跑 `python rl/test_v75c.py`，保留旧接口逐拍一致。接口 smoke 通过，build-rl 的 CTest 142/142。下一步核对截断与探索分布。

## 2026-12-24 · V7.5-D0 物理吞吐

[报告与复测命令](docs/V75D.md)。在 `run/v75d-WhCvL9NN` 用 MuJoCo Warp 4.2.0、Warp 1.20.1 和 RTX 5080 测试 24～4,096 实例。4,096 实例混合路每秒约 31,778 段 20 ms 物理积分，轮速 P99 差 0.426 rad/s。未打通 GPU 闭环，不能代替原生验收。原生 24 线程跨轨迹调度，同样 98,304 拍，24/48/96 条轨迹分别每秒 11,075/14,268/15,346 步，逐拍一致。后续训练选 48×128，兼顾采样和 GAE 时长。下一步核对新增记忆特征，保留 V7.5.3 冻结权重。

## 2026-12-24 · V7.5-D 开工前基线

复跑下方冻结模型命令，V7.5-C 的双步长道路逐场表、配对表、标定版判定和 48 条诊断记录都与归档逐字节一致。原命令漏了把标定权重复制到评测目录，导致最后的诊断入口找不到权重，现已补上。证据在 `run/v75d-WhCvL9NN/eval` 与同级 `probe.tsv`。下一步对比原生物理和 GPU 采样的一致性与吞吐。

## 2026-12-24 · V7.5-C 验收完毕，暂停扩种子

**保留 V7.5.3 作平地对照。** [Stage 3 结果](docs/V75C.md)使用 D250、8/4 N·m，50 Hz PPO 与 500 Hz 世界系云台。Stage 2 种子 450000000，地形种子 510000000。末批标定版两档步长均通过 M3 30/30、急停 13/13、S 弯 26/26，128 秒净位移 5.51/2.24 mm，末段俯仰 0.155°，达到 <10 mm 和 <0.20°。但十种构型驻车只过 5/10。原始 EMA 两档都未过驻车。标准档 20/20、运动档 0/4，飞智驾驶场在约 18.84 秒碰框。

[道路配对](reference/rl-v75c/roads/summary.tsv)主步长从 27/48 降到 24/48，半步长从 29/48 降到 24/48。均无救回。主步长新丢两场混合路跟速和一场右侧沟槽碰框。[六条退步道路的平地诊断](reference/rl-v75c/probe.tsv)显示平均超速，混合路原路面则有超速和欠速交替。先查测速窗内的误差方向和十构型驻车平衡点，再考虑下一轮训练。未满足扩种子条件，未跑公开 352 场、新盲测或新实体试驾。没有替换默认控制器。

本次在训练环境执行 `u=run/v75c-v9FojASw; python rl/v75c_eval.py "$u/train" "$u/eval" >"$u/eval.log" 2>&1`，归档后执行 `python rl/v75c_probe.py reference/rl-v75c reference/rl-v75c/probe.tsv`。53 项 Python 测试通过。下次从冻结权重复测，不必重新训练。

~~~bash
set -e
export PYTHONPATH=build-rl:rl:tools PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
u=$(mktemp -d run/v75c-replay-XXXXXXXX)
b=reference/rl-v75c
python rl/v75c_eval.py "$b" "$u/eval" >"$u/eval.log" 2>&1
cmp "$u/eval/roads/scores.tsv" "$b/roads/scores.tsv"
cmp "$u/eval/park/verdict.json" "$b/park/verdict.json"
cp "$b/park/actor.npy" "$u/eval/park/"
python rl/v75c_probe.py "$u/eval" "$u/probe.tsv" >"$u/probe.log" 2>&1
cmp "$u/probe.tsv" "$b/probe.tsv"
~~~

## 2026-12-24 · V7.5-C 单种子训练完成

D250，世界系云台，种子 510000000。执行 `u=run/v75c-v9FojASw; python rl/v75c_train.py "$u/train" >"$u/train.log" 2>&1`。9,766 批，60,002,304 步，耗时 5,139.75 秒。采样约占 91.6%，详见[吞吐记录](docs/TrainingSpeed.md)。逐批数值有限，最大 KL 0.01692 以下，平地 25,000,960 步。已核对 391 组配置可重建，按原规则重复标定逐项一致。末批未标定 EMA 的十种 3 m/s 开发场与两条长驾驶通过，128 秒驻车净位移 35.91 mm，俯仰 0.215°，驻车仍未过。未据此更换模型。

[训练归档](reference/rl-v75c/)含末批原始参数、EMA 和标定权重、采样清单、首次失败片段及更新曲线。下一条复现命令为 `u=$(mktemp -d run/v75c-replay-XXXXXXXX); PYTHONPATH=build-rl:rl:tools python rl/v75c_eval.py reference/rl-v75c "$u/eval" >"$u/eval.log" 2>&1`。

## 2026-12-24 · Stage 3 同场评测准备

已启动[单种子训练](docs/V75C.md)。输出目录 `u=run/v75c-v9FojASw`。在训练环境运行 `python rl/v753_roads.py "$u/verify"`、`python rl/v753_eval.py "$u/verify-ext"`。逐字节核对旧权重的 48 场双步长道路，以及标准与额外高度驻车、再起步、高速及光幕扰动四张表，均与 V7.5.3 归档一致。两份相同道路表配对后零得失，53 批试跑模型被正式入口拒绝。53 项 Python 测试通过。

等 `python rl/v75c_train.py "$u/train"` 结束后执行 `PYTHONPATH=build-rl:rl:tools python rl/v75c_eval.py "$u/train" "$u/eval" >"$u/eval.log" 2>&1`。门槛与停训条件见上文链接。

## 2026-12-24 · Stage 3 采样核对与试跑

D250，轮端 8 N·m、云台 4 N·m。复跑昨天的命令，48 场双步长两版逐场表与归档逐字节一致。世界系伺服下抽查 28 条训练道路，初级 11,200 拍、满难度 9,055 拍。训练采样和独立评测的位姿、速度、终止拍与球距峰值一致。按原规则从未标定版重建的权重逐项等于 V7.5.3。V7.4、V7.5、V7.5.2、V7.5-C 专项自测和 53 项 Python 测试通过。

在 `run/v75c-v9FojASw` 执行 `python rl/test_v75c.py` 和 `python rl/v75c_train.py "$u/pilot" --batches 53`。前 50 批只预热 Critic，Actor 权重未变，解冻后第 3 批 KL 为 0.00379。试跑不作为正式成绩。

下一步在训练环境执行 `u=$(mktemp -d run/v75c-XXXXXXXX); PYTHONPATH=build-rl:rl:tools python rl/v75c_train.py "$u/train" >"$u/train.log" 2>&1`。从 V7.5.2 的末批 EMA 续训，种子 510000000，9,766 批共 60,002,304 步，14 路地形与扰动、10 路平地。只评末批，主结果按 V7.5.3 原规则标定驻车列，未标定 EMA 另报。不按开发成绩回选。平地任一门槛未过就暂停，保留失败场次，不开多种子。

## 2026-12-23 · 收工与下次续做

今天停在 [V7.5.3 平地验收](docs/V753.md)。D250 单种子 450000000，离线标定版双步长均通过平地门槛，V7.5.2 未标定版仍有驻车偏移和慢摆。已核对两份模型的判定、冻结权重哈希和道路逐场表。没有启动 Stage 3、多种子训练、公开路测或新盲测。

明天先在 TrayBot-C 训练环境复核开发道路，再按 [Stage 3 计划](docs/V7-Plan.md#stage3)核对采样与回放。下列命令只复测，不训练。预期未标定版通过 25/48、26/48，标定版通过 27/48、29/48。

~~~bash
set -e
u=$(mktemp -d run/v753-replay-XXXXXXXX)
PYTHONPATH=build-rl:rl:tools python rl/v753_roads.py "$u/roads" >"$u/roads.log" 2>&1
cmp "$u/roads/scores.tsv" reference/rl-v753/roads/scores.tsv
~~~

## 2026-12-23 · V7.5.3 地形训练前对照完成

D250、V7.5.2 EMA 和 V7.5.3 标定版，固定初版 V7 transitions 开发清单 160000000～160000047。python rl/v753_roads.py run/v753-gLZ4eaLH/road-final 重建[开发逐场表](reference/rl-v753/roads/scores.tsv)。标定版 1 ms 和 0.5 ms 通过 27/48、29/48，完赛 36/48、37/48。相对 EMA 救回 3/3、退步 1/0，主步长凹坑 160000004 偏航 MAE 0.1387 rad/s。初次统计对照误取 phase-c 的 16/48，核对两份清单完全相同后改用 transitions 的 21/48，重跑得到相同的新模型逐场表。未训练地形，未跑公开或新盲测。复测在新目录执行 python rl/v753_roads.py "$u/roads"。见[双步长结果和命令](docs/V753.md)。

## 2026-12-23 · V7.5.3 驻车标定版通过双步长平地门槛

D250，V7.5.2 EMA 加驻车列离线标定，未追加 PPO。python rl/v74_eval.py reference/rl-v753 run/v753-gLZ4eaLH/regate reference/rl-v752/stage2。两档 M3 30/30、急停 13/13、双向 S 弯 26/26、站立 24/24、标准档 20/20。128 秒净位移 1.71/1.72 mm，末 24 秒俯仰约 0.178°，达到 < 10 mm 和 < 0.20°。主步长冷启动仍短暂后退 12.85 mm。另测十种构型和八种非预设构型，两档均全过。运动档仍为 0/4，飞智原场地碰框。修正汇总函数重名和额外停走统计窗口，复核旧版判定未变。Python 53/53。见[实验报告](docs/V753.md)。下一项核对 48 场开发道路，尚未启动地形训练。

## 2026-12-23 · V7.5.3 冻结驻车标定候选

D250，复现 V7.5.2 的 park-time.tsv，逐字节一致。零指令标称平衡输入下原网络要求轮速增量 −0.265 rad/s 和世界系俯仰 +0.433°。开发对照中直接放大位移增益两倍让 1030 mm 定线密度车倾角越界，放弃。改用共享驻车状态列校准，十构型 1 ms 驻车 10/10、站立 24/24。只调整首层 159 列，没有再训 PPO。零驻车标志同输入输出逐位不变，镜像通过，Python 53/53。python rl/v753.py run/v753-gLZ4eaLH/check 复现冻结权重，见 reference/rl-v753。下一步执行 python rl/v74_eval.py reference/rl-v753 "$u/gate" reference/rl-v752/stage2 做双步长复核。原纯 PPO 的失败结论保留。

## 2026-12-23 · V7.5.2 两档驾驶全过，驻车未过，暂停

D250，种子 450000000，从 V7.5 第一阶段末批执行 python rl/v74_train.py run/v752-hbmnlctD/s2 450000000 --source reference/rl-v75/stage1 --grid --features 35 --wide --calibrated --stabilize。4,883 批共 30,001,152 拍，670.16 秒。原始和 EMA 末批在 1 ms、0.5 ms 均通过 M3 30/30、急停 13/13、S 弯 26/26、站立 24/24、标准档 20/20。正式 EMA 净位移 12.71/12.58 mm，末段俯仰均约 0.224°，要求小于 10 mm、0.20°。第 5 秒位置已达 11.07 mm，末段有 1.04 Hz 云台慢摆。运动档 0/4，飞智驾驶场回放碰框。两份归档复测一致，Python 53/53。未改默认控制器，未进入地形、多种子、公开道路或盲测。

[实验报告与命令](docs/V752.md) · [正式判定](reference/rl-v752/stage2/verdict.json) · [分段证据](reference/rl-v752/park-time.tsv)。下次先用独立输出目录执行 PYTHONPATH=build-rl:rl:tools python rl/v752_park.py reference/rl-v752 "$z/park-time.tsv"，核对冷启动位置偏移和稳态摆动。

## 2026-12-23 · V7.5.2 扩展回放核对

python rl/v752_eval.py study reference/rl-v751/stage2 run/v752-hbmnlctD/baseline-study 复现原版两份权重的 260 条高速和传感器扰动记录、40 条双步长驻车记录。contrast 复测第 3,500 批，五份归档文件逐字节相同。Python 回归 53/53。新训练已启动，未使用任何评测反馈，命令和后续复测见[实验记录](docs/V752.md)。

## 2026-12-23 · V7.5.2 更新和导出自测通过

run/v752-hbmnlctD/test.log 记录 python rl/test_v752.py、rl/test_v751.py、rl/test_v75.py、Python 回归 53/53 和两批 CUDA 小试。首批训练指标与 V7.5.1 一致，模拟调用后期更新时 KL 有限、末端学习率 0.000025，EMA 导出一致。未改奖励或原生控制。下一步在独立目录执行 python rl/v74_train.py run/v752-hbmnlctD/s2 450000000 --source reference/rl-v75/stage1 --grid --features 35 --wide --calibrated --stabilize，正式门槛尚未测。

## 2026-12-23 · V7.5.2 冻结对照

D250 世界系云台，训练种子 450000000。run/v752-hbmnlctD 下执行 python rl/v74_eval.py reference/rl-v751/stage2 run/v752-hbmnlctD/base reference/rl-v75/stage2，逐场表与判定均一致。另用同一 gate 复测第 3,500 批，两档 M3 30/30，末批仍为 29/30 和 30/30。已记录[比较方法和放行条件](docs/V752.md)。可用 sha256sum -c reference/rl-v752/baseline3500/SHA256SUMS 复核，下一步验证后期更新和 EMA，尚未开始新训练。

## 2026-12-23 · V7.5.1 主步长 29/30，按双步长门槛暂停

D250，V7.5 第一阶段冻结权重，种子 450000000，执行 `python rl/v74_train.py "$z/s2" 450000000 --source reference/rl-v75/stage1 --grid --features 35 --wide --calibrated`，z=run/v751-kP9SfF5E。4,883 批共 30,001,152 拍，910.88 秒。原 630 mm 两车恢复，1030 mm 定线密度车在 4.5 秒时已达到 3.458 m/s，主步长速度 MAE 0.101341，超过 0.10。0.5 ms 下 0.086578，M3 30/30。急停 13/13、S 弯 26/26、站立 24/24、标准档 20/20，两档均过。128 秒驻车净位移 7.48/7.47 mm、俯仰 0.104°/0.104°。低速稳球与驻车横滚退步，标准档右轮过台阶时力矩波动明显，运动档 0/4，飞智原场地倾角越界。未替换末批，未改默认配置或门槛。未进入地形、多种子、公开道路和新盲测。

[报告与命令](docs/V751.md) · [冻结结果](reference/rl-v751/stage2/verdict.json) · [对照曲线](reference/rl-v751/progress.png)。末批归档复测逐场和判定一致。下次先用新路径执行 `PYTHONPATH=build-rl:rl:tools python rl/v74_eval.py reference/rl-v751/stage2 "$z/new-gate" reference/rl-v75/stage2`。重点检查高杆加速末段减矩时机、低速稳球和 2.21 Hz 横滚慢摆。

## 2026-12-23 · V7.5 历史检查点补测完成

已按 V7.5.1 的监控规则回放 V7.5 的十份关探索权重，种子与工况不变。高速十种构型曾有四次全过，都同时存在长驻车俯仰或净位移超标。用 `python rl/v751.py reference/rl-v751/baseline "$z/recheck-baseline"` 重建 120 条监控记录，逐字节一致。z=run/v751-kP9SfF5E。[证据和命令](docs/V751.md)。V7.5.1 正式训练仍按固定预算执行，待核对末批和两档步长。

## 2026-12-23 · V7.5.1 奖励和开发监控核对通过

D250，沿用 V7.5 的世界系云台和第一阶段末批。调整速度、偏航、运动时的窄核稳球奖励和停稳后的角速度代价。[方案及命令](docs/V751.md)。run/v751-kP9SfF5E 中的 base 双步长表和判定逐字节复现。执行 `python rl/test_v751.py` 与 `python rl/test_v75.py`，十种高速构型和两条长驾驶记录均与冻结成绩一致，Python 测试 53/53。用 --batches 2 验证 CUDA 更新和 12 行监控表，未用试跑权重。下一步按同一配方从原第一阶段训练 4,883 批，双步长正式复测。

## 2026-12-23 · V7.5 两组同种子验收完成，按平地门槛暂停

D250，第一阶段种子 440000000，第二阶段 450000000。世界系云台加球距罚分后，双步长均为 M3 28/30、急停 13/13、双向 S 弯 26/26、站立抗扰 24/24。3 m/s 十场球距达标，630 mm 两车欠速，驻车俯仰 0.2087°/0.2083° 超过 0.20°。标准档 18/20，运动档 0/4，飞智原场地碰框。世界系原奖励组为 21/30、9/13、22/26，短杆同样欠速，制动段最差球距峰值 147.18 mm，主组 64.80 mm。无额外限速，未改默认控制器。未进地形、多种子、公开道路或新盲测。

[四组汇总](reference/rl-v75/summary.tsv) · [报告和命令](docs/V75.md)。z=run/v75-MZ9PiLJa。原奖励对照执行 `python rl/v74_train.py "$z/world" 450000000 --source reference/rl-v75/stage1 --grid --features 35`，用时 663.74 秒。两组归档末批逐场复测一致。下次先在训练环境用新目录复核 `PYTHONPATH=build-rl:rl:tools python rl/v74_eval.py reference/rl-v75/stage2 "$z/gate-new" reference/rl-v74/stage2`。后续重点核对 4.5 秒入窗速度、1.67 Hz 驻车慢摆，并同时守住偏航和标准档。

## 2026-12-23 · V7.5 主组球距全过，平地仍差两场跟速和驻车俯仰

D250，世界系云台，沿用 35 mm 外额外罚分。z=run/v75-MZ9PiLJa，执行 `python rl/v74_train.py "$z/s2" 450000000 --source reference/rl-v75/stage1 --grid --features 35 --wide`。第二阶段 30,001,152 拍耗时 642.01 秒。双步长 M3 28/30，急停 13/13、双向 S 弯 26/26，站立抗扰 24/24。630 mm 两车加速慢，速度 MAE 0.1130、0.1445 m/s。128 秒驻车净位移 5.09/4.72 mm，俯仰 0.2087°/0.2083°，未低于 0.20°。标准档退到 18/20，运动档 0/4，飞智原场地提前碰框。未进地形。

[主组报告与命令](docs/V75.md) · [逐场归档](reference/rl-v75/stage2/)。复测用 `python rl/v74_eval.py reference/rl-v75/stage2 "$z/new-gate" reference/rl-v74/stage2`，已验证末批 TSV 和判定逐字节一致。下一步完成已启动的同种子原奖励对照，不回选中间权重。

## 2026-12-23 · V7.5 第一阶段双步长站立抗扰均过 24/24

D250，种子 440000000，执行 `python rl/v74_train.py "$z/s1" 440000000 --features 35`，z=run/v75-MZ9PiLJa。10,002,432 拍用时 238.81 秒，最差球距 RMS 4.09/4.07 mm，128 秒净位移 5.76/5.64 mm。驾驶开发组 12/20，高速仍有碰框。归档末批的复测表逐字节相同，见[第一阶段](docs/V75.md#第一阶段)。复测用 `python rl/v74_eval.py reference/rl-v75/stage1 "$z/check1-new" reference/rl-v74/stage2`。第二阶段从此处分别用原奖励和 35 mm 外额外罚分训练，均用种子 450000000，平地未过不进地形。

## 2026-12-23 · V7.5 接口与奖励核对完成

D250，新增 50 Hz 世界系盘面目标和 500 Hz 姿态补偿，保留原有轮端、164 维观测和公共执行器。第二阶段主组沿用 V7.4-B 的 35 mm 外连续球距罚分，同步保留原奖励对照。[方案与单测](docs/V75.md)。在 run/v75-MZ9PiLJa 下复现 V7.4 和 V7.4-B，接入后重跑 V7.4 的 TSV 与判定逐字节一致。首次对照误传缺少 manual.tsv 的 V7.3 目录，改用已配齐两张表的同一基线重新比对。默认控制器未动。

原生 CTest 120/120，训练构建 142/142，Python 53/53 和 reference/smoke.cpp 通过，见 verify.log。复测用 `PYTHONPATH=build-rl:rl:tools python rl/test_v75.py`，已单独验证两组 PPO 奖励，35 mm 内相同，36～110 mm 扣分逐毫米递增。下一步用种子 440000000 从零训练第一阶段。

## 2026-12-23 · V7.4-B 第二阶段未通过，保留 V7.4 平地基线

D250，从 V7.4 种子 440000000 的第一阶段继续，第二阶段种子 450000000。原 164 维输入、联合课程，只改大球距代价。末批双步长 M3 均 20/30，急停 5/13、8/13，左右 S 弯均 22/26。128 秒净位移 7.53/9.95 mm，俯仰 0.175°/0.176°。3 m/s 十场峰值都回到 100 mm 内，但转向不足，偏航 MAE 全部超过 0.10 rad/s。急停在 11.58～11.59 秒球距超标。标准档 18/20，运动档 0/4，飞智原场地仍碰框。未改默认配置，未进地形、多种子、公开道路和盲测。

[报告与命令](docs/V74B.md) · [归档](reference/rl-v74b/stage2/)。z=run/v74b-6BXl6gZj。执行 `python rl/v74_train.py "$z/s2" 450000000 --source reference/rl-v74/stage1 --grid --features 3 --wide`，第 500 批与原尺寸小试相同。归档重新评测逐场一致。下次先用新路径执行 `PYTHONPATH=build-rl:rl:tools python rl/v74_eval.py reference/rl-v74b/stage2 "$z/verify-gate" reference/rl-v74/stage2 >"$z/verify-gate.log" 2>&1`。保留第 4000、4500 和末批诊断，原开发组全过时已出现高速偏航退步，不能凭中间成绩放行。

## 2026-12-23 · V7.4-B 四组小试及原尺寸复核

D250，450000000，联合课程每组 500 批。B0～B3 在固定 20 场依次过 12、15、16、18 场，新增高速开发组过 10、12、14、10 场。屏蔽比力的 166 维组也和原 164 维差别很大。另测 164 维只加大球距代价，20/20、24/30，峰值上限从 144.3 降至 96.8 mm，平均球距 RMS 仍有退步。按 [V7.4-B](docs/V74B.md) 命令运行，[归档](reference/rl-v74b/pilot/)重测四张表一致。下一步用 `python rl/v74_train.py "$z/s2" 450000000 --source reference/rl-v74/stage1 --grid --features 3 --wide` 验证完整训练，z=run/v74b-6BXl6gZj。

## 2026-12-23 · V7.4-B 观测与奖励

D250，50 Hz 从零 PPO。按 [V7.4-B 的复测命令](docs/V74B.md)复现 V7.4 末批，判定和逐场表逐字节一致。新增两轴盘面切向比力，每 20 ms 对已到达样本求均值。新增可选的球距超出 35 mm 代价。用种子 432000000 验证镜像、复位、真值隔离、新权重置零的轨迹等价和奖励方向，CUDA Graph 跑通 3 批。build 和 build-rl 的 CTest 分别通过 120/120 和 141/141，Python 53/53，接口自测通过。日志在 run/v74b-6BXl6gZj。下一步按报告的四组命令比较 500 批，尚未判定正式门槛。

## 2026-12-23 · V7.4 第二阶段未放行

D250 从零 PPO，440000000 → 450000000，联合课程，累计 40,003,584 拍。末批两档步长均为 M3 25/30、急停 13/13、双向 S 弯 26/26、站立抗扰 24/24。128 秒净位移 1.88/3.17 mm，俯仰均约 0.145°。3 m/s 的五场失分都超过 30 mm 球距 RMS，其中三场峰值也超过 100 mm。主要发生在起步和制动。标准档 20/20，运动档 0/4，飞智原场地回放约 18.23 秒碰框，较上版提前 2.46 秒。按约定暂停，未做第三阶段、多种子、公开道路和独立盲测，未更换默认控制器。

[报告和命令](docs/V74.md) · [冻结权重、曲线和逐场结果](reference/rl-v74/stage2/)。本轮 z=run/v74-kwiY2Jfo，执行 `python rl/v74_train.py "$z/s2" 450000000 --source reference/rl-v74/stage1 --grid`、`python rl/v74_eval.py "$z/s2" "$z/gate" "$z/base"`。归档重跑的判定和各表逐字节一致。下一次先在 traybot 环境执行 `PYTHONPATH=build-rl:rl:tools python rl/v74_eval.py reference/rl-v74/stage2 "$z/verify-gate" "$z/base" >"$z/verify-gate.log" 2>&1`，使用新的输出路径。优先复查五场加减速段的盘面目标、实际响应和球位，保留运动档与原驾驶场回归。

## 2026-12-23 · V7.4 第二阶段五组小试

D250，同一份第一阶段末批、种子 450000000、每组 500 批。执行 docs/V74.md 中的五条 pilot 命令。原采样、联合课程、预测奖励、192 环境、联合课程加预测奖励分别过 13、20、14、14、16 / 20。组合组丢了高速 S 弯偏航，驻车净位移也超过 10 mm。见 reference/rl-v74/pilot。build-rl 的 CTest 141/141 及 Python 53/53 已完成。选择单独使用联合课程，执行 `python rl/v74_train.py "$z/s2" 450000000 --source reference/rl-v74/stage1 --grid`，z 为 run/v74-kwiY2Jfo。双步长门槛尚未判定。

## 2026-12-23 · V7.4 第一阶段

D250，种子 440000000，执行 `python rl/v74_train.py "$z/s1" 440000000`，z 为 run/v74-kwiY2Jfo。1,628 批的末批通过 16/20 开发驾驶，3 m/s 四场失分，急停倾角越界。双步长站立抗扰均为 24/24，128 秒驻车净位移 3.67/6.77 mm。两次站立与驻车表完全一致。冻结权重和轨迹摘要在 reference/rl-v74/stage1。下一步同一权重用种子 450000000 做第二阶段 500 批小试，完整门槛仍待测。

## 2026-12-23 · V7.4 观测和回放接口

[V7.4](docs/V74.md) 保留 D250 和逐轮增量伺服。加入整形参考、变化率、相对速度和转向特征。切换 24/192 环境时每批均为 6,144 拍。运动档未引入额外限速。V7.3 冻结回归的标准档 4/20、运动档 0/4，飞智实录主步长在 20.686 秒提前结束，见 reference/rl-v74/base/manual.tsv。

在 run/v74-kwiY2Jfo 核对基线，四张表与 V7.3 归档一致。原生构建和 CTest 120/120、接口 smoke、Python 53/53 及 python rl/test_v73.py 和 python rl/test_v74.py 通过。标准与运动档均比较训练和回放的首段计分参考。build-rl 全套 CTest 另记。下一步按 docs/V74.md 核对第一阶段末批和开发组。

## 2026-12-23 · V7 后续对照计划与冻结基线复核

**V7.3 仍未过平地验收。** D250，Stage 1/2 训练种子 400000000 / 410000000。按[复核命令](docs/V7-Plan.md#复核基线)执行 `python rl/v73_gate.py reference/rl-v73/stage2 "$check/gate"`，输出在 `run/v73-review-r7UM1UwO/gate`。两档步长共 138 场，逐场表、配对表、驻车表、放行判定与归档逐字节一致。3 m/s 入弯首秒车身横滚最大 0.0363° / 0.0362°，约 6.8 秒时平均球距已到 55.2 / 55.0 mm。仅凭车身横滚无法解释失分，后续要分开检查目标角、关节响应和球速。

[V7.4～V7.6](docs/V7-Plan.md#flat-gate) 仅更新计划。下一步先核对连续驾驶原始指令和计分参考，再做单电机伺服下的配对训练。新模型、世界系云台和分阶段训练均未启动。保留双步长 M3 30/30、急停 13/13、S 弯 26/26 和长驻车门槛，未过先停。

## 2026-12-23 · V7.3 Stage 2 归档全速回归、零矩扫描与转弯失分对照

**停止于 Stage 2。** D250，24 路，种子 410000000，按 [V7.3](docs/V73.md) 执行 `python rl/v73_train.py "$z/s2" 2 410000000 reference/rl-v73/stage1`，z 为 run/v73-OijXHd7H。两阶段合计 40,003,584 步，约 13 分 51 秒。双步长均为 M3 10/30、急停 2/13、双向 S 弯 4/26，均要求全过。3 m/s 直行速度 MAE 超 0.10，正式转弯十场球距超标，八场碰框。128 秒净位移 3.95/2.52 mm、俯仰 0.136/0.140°，满足 10 mm 和 0.20° 门槛，横滚仍有摆动。开发组 3,000 批至末批 8/20 降至 4/20。未启动地形、多种子、公开或盲测。

归档 reference/rl-v73/stage2 和 plots。复测命令 `check=$(mktemp -d run/v73check-XXXXXXXX) && python rl/v73_gate.py reference/rl-v73/stage2 "$check/gate"`。138 场、60 条转向对照、两份权重的开发表和末批零矩扫描复现一致，Python 53/53。下一步先分析高速转向和训练后期退步。

## 2026-12-23 · V7.3 Stage 1 归档单种子低速训练、八项回归与零矩扫描

D250，`python rl/v73_train.py "$z/s1" 1 400000000`，z 为 run/v73-OijXHd7H。10,002,432 步用时 203.3 秒。双步长抗扰 24/24，128 秒净位移 2.05/4.14 mm，俯仰 0.136/0.136°，驾驶开发组 0/20。每路四任务均覆盖，完成 62 条 96 秒驻车。末批与检查点、扫描复算、归档哈希一致，Python 53/53。见 docs/V73.md 和 reference/rl-v73/stage1。下一步 `python rl/v73_train.py "$z/s2" 2 410000000 reference/rl-v73/stage1`，Stage 2 门槛待测。

## 2026-12-23 · V7.3-0 标定逐轮增量动作、扩展姿态范围并交叉采样

D250，50 Hz 全网策略使用实测轮速增量。830 mm 两种质量模式 78 条标定，静止、约 1 和 3 m/s 首拍均可给单轮 ±8 N·m。固定质量小差模 0.18 持续 200 ms，偏航为 0.494、0.494、0.500 rad/s。选探索标准差 0.19/0.28/0.04/0.04。命令 `python rl/test_v73.py`、`python rl/v73_probe.py "$z/cal"`，z 为 run/v73-OijXHd7H。三批 CUDA Graph 自检独立丢弃。CTest 120/120 和 140/140，Python 53/53，接口自测与 V7.2 双步长 138 场及驻车复测通过。见 [V7.3](docs/V73.md) 和 reference/rl-v73/calibration。待单种子 Stage 1，暂未决定闭环是否达标。

## 2026-12-23 · V7.2 Stage 2 归档单种子双步长门槛和高速失衡诊断

**暂停在 Stage 2。** D250，50 Hz PPO、500 Hz 单电机伺服、1 kHz 公共执行器。两阶段 40,003,584 步，约 14.2 分钟。第二阶段用 `python rl/v72_train.py "$z/s2" 2 340000000 "$z/s1"`，局部变量 z 为 run/v72-KJ7vg4Fg。纯驻车训练交替从冷启动和锁存记忆开始。评测均为冷启动。1 ms 和 0.5 ms 下 M3 均 10/30，急停 2/13，双向 S 弯 0/26，均须全过。1.2 m/s 十场跟速超标，3 m/s 十场转向前倾角越界，未饱和。128 秒净位移 1.36/1.51 mm，低于 10 mm。俯仰 0.287/0.290°，高于 0.20°。主频 2.54 Hz。未进入 Stage 3、多种子、公开和盲测。

归档见 [V7.2](docs/V72.md) 与 reference/rl-v72/stage2。初次离线复算对提前结束的局多取末帧，已修正并核对原生计分。完整重放两次均与归档一致。两套 CTest 120/120 和 139/139，Python 53/53，接口自测、V7.2 定向自测和 Ruff 通过。复测起点为 `check=$(mktemp -d run/v72check-XXXXXXXX) && python rl/v72_gate.py reference/rl-v72/stage2/actor.npy "$check/gate"`，使用 docs/V72.md 所列环境。

## 2026-12-23 · V7.2 Stage 1 单种子低速训练与驻车采样核查

D250，随机初始化全网 PPO。按 docs/V72.md 执行 `python rl/v72_train.py "$z/s1" 1 330000000`，1,628 批共 10,002,432 步。两档步长十秒站立 24/24，低速开发场 0/6，1.2 m/s 直行速度 MAE 0.781 m/s，128 秒漂移 8.67/8.71 m。末批噪声下 24 场只有 3 场锁存驻车。归档 reference/rl-v72/stage1，末批权重核对一致，Python 53/53。下一步 `python rl/v72_train.py "$z/s2" 2 340000000 "$z/s1"`，按两档步长核查 Stage 2，未测地形。

## 2026-12-23 · V7.2-0 校验复位历史、独立共差模探索和多速度偏航响应

D250，旧 V7.1 复现 138 条一致，首拍比力与法向力近零，5 ms 首帧光幕。固定质量 830 mm，差模 0.12 从静止到 3.06 m/s，200 ms 末偏航由 0.647 降至 0.274 rad/s。种子 320000000，选择 std 0.07/0.12/0.04/0.04，平均饱和率 0.036%。见 [V7.2](docs/V72.md)、reference/rl-v72/calibration。z=run/v72-KJ7vg4Fg，python rl/test_v72.py、python rl/v72_probe.py "$z/check"、smoke、CUDA Graph 短测、CTest 120/120 与 139/139、Python 53/53 均通过。下一步 python rl/v72_train.py "$z/s1" 1 330000000。

## 2026-12-23 · V7.1 Stage 2 完成四千万步单种子门控，记录转向、超速与驻车失分

D250，阶段采样种子 310000000，z=run/v71-jimpd7BZ。执行 python rl/v71_train.py "$z/s2" 2 310000000 --source "$z/s1"、python rl/v71_gate.py "$z/s2/actor.npy" "$z/gate"、python rl/v71_diagnose.py "$z/s2/actor.npy" "$z/gate" "$z/diagnosis"。训练两段累计 40,000,512 步，约 907 秒。双步长站立 24/24，M3 0/30，急停 2/13，双向 S 弯 0/26。3 m/s 速度 MAE 0.155～0.272 m/s，高于 0.10。全部转向偏航超标，3 m/s 线密度五场均提前终止。128 秒净位移 133.95/206.00 mm，超过 10 mm，俯仰 0.157/0.153° 达标。按门控停止，未训 Stage 3、未扩种子、未跑公开和留出，未改默认配置。见 [V7.1 报告](docs/V71.md) 和 reference/rl-v71/stage2。Python 53/53，归档复核 138 条得分及诊断表一致。复测 python rl/v71_gate.py reference/rl-v71/stage2/actor.npy "$(mktemp -d run/v71check-XXXXXXXX)/gate"。

## 2026-12-23 · V7.1 Stage 1 完成单种子全网 PPO 与双步长站立回归

D250，300000000，python rl/v71_train.py "$z/s1" 1 300000000。10,002,432 步，224.8 秒。双步长站立 24/24，驾驶 6/6 完赛但跟速失分，驻车净位移 20.49 / 36.94 mm。导出和驻车复现通过，Python 53/53。见 docs/V71.md、reference/rl-v71/stage1。下一步 python rl/v71_train.py "$z/s2" 2 310000000 --source "$z/s1"，末批评测全部 Stage 2 门槛。

## 2026-12-23 · V7.1-0 标定直接动作 PPO，验证特权隔离和高速跟踪奖励

D250，纯 160 维 Actor，196 维特权 Critic。固定 281000000 做 python rl/test_v71.py "$z/scan"，z=run/v71-jimpd7BZ。起始标准差轮端 0.10、云台 0.04，下界 0.005、0.002。3.0 降至 2.9 m/s 欠速每拍增益 0.02709。接口、双构建 CTest 120/120、138/138、Python 53/53 和原 V7 归档核验通过。见 [V7.1](docs/V71.md) 和 reference/rl-v71/calibration。下一步 python rl/v71_train.py "$z/s1" 1 300000000，单种子前两阶段后严格检查门控。

## 2026-12-23 · V7-7 完成三种子同场验收并归档独立盲测

D250，1 ms，三条训练链共享站立起点，末段种子 203000000、243000000、253000000。公开常规 152～153/156、挑战 97～103/156、边界 13～15/40。独立留出 270000001～270000240 只运行一次，分别过 102～103/104、61～67/104、9～12/32。M4 各 200/200，M3 各 20/30。3 m/s 全部完赛但速度 MAE 超过 0.10 m/s，未通过整车验收。驾驶场飞智回放三份均碰框。半步长复测 86 场，保留原判。后续先查高速跟速与稳球的取舍，另查坡道侧缘碰框及静止微抖。默认控制器未改，未测实体手柄。

输出 z=run/v7bc-3mFTXs5d。冻结后按批运行 python rl/v7_eval.py "$z" timing、public special half、manual、blind，再运行 python rl/v7_final.py "$z" recover 与 python rl/v7_final.py "$z" report "$z/final"。两套 CTest 120/120、137/137，Python 53/53，接口和站立复现通过。归档 reference/rl-v7/final/，25 个非盲测报表可逐字节重建。下一条复核命令 PYTHONPATH=build-rl:rl:tools python rl/v7_verify.py。见 [V7-7](docs/V7-7.md)，这批留出已揭晓。

## 2026-12-23 · V7-7 冻结三条驾驶和地形训练链及独立道路清单

D250，三条 B/C 训练链共用 Phase A 起点，末批 203000000、243000000、253000000。各开发道路 21/48、驾驶 9/25。参考 reference/rl-v7/training/。运行 python rl/v7_final.py "$z" pack 和 python rl/v7_eval.py "$z" prepare，已与 37516 组参数核对独立盲测 270000001～270000240，确认归档权重和代码摘要。见 reference/rl-v7/final/freeze/。下一步 python rl/v7_eval.py "$z" timing public special half manual blind。

## 2026-12-23 · V7 补训换向和急停，复核回中失稳与坡道碰框

D250，203000000，整局参数 PPO 360 批。32 条额外换向双步长完赛并停稳由 25/64 升到 64/64。开发道路通过 21/48，驾驶完赛 24/25、通过 9/25。128 秒净漂移 1.10/0.20 mm，但俯仰标准差升至约 0.45°。飞智在平地完赛，驾驶场 17.22 秒碰框。两套 CTest、Python、smoke 与旧站立复现通过。命令见 docs/V7-BC.md，证据 reference/rl-v7/transitions/。另两条训练链使用 bash rl/v7_repeat.sh "$z/seed4" 40000000 和 seed5、50000000，等末批后冻结评测。

## 2026-12-23 · V7 Phase C 训练地形课程并复核道路与连续驾驶

D250 单种子 200000000，1200 批 3686400 步。开发 16/48，驾驶 9/25，驻车 3.14/2.20 mm。训练与评测轨迹、双步长评分和 ServoV7 通过。mixed-1 回零后加速，9.314 s 倾角越界，飞智 16.195 s 碰框。见 docs/V7-BC.md 和 reference/rl-v7/phase-c/。复测 python rl/v7_dev.py "$z/check-c" reference/rl-v7/phase-c/actor.npy。下一步先解决持续驾驶失稳。

## 2026-12-23 · V7 Phase B 完成单种子绝对轮速驾驶训练和开发复测

D250，种子及主线 28355526 步见 reference/rl-v7/phase-b/cost.tsv。bash rl/v7_course.sh "$z"。15 场平地 9 过、全部完赛，48 场道路 15 过，25 条驾驶 9 过。双步长驻车 3.28/2.49 mm。2.5、3 m/s 欠速，飞智第 16.513 秒碰框。120/137 项 CTest 分别全过，Python 53 项、smoke、镜像与推理单测通过。下一步以归档 actor.npy 训练地形，再复核驾驶。

## 2026-12-23 · V7 改用绝对轮速和扩展因果观测，双步长复核站立与驻车

D250 固定 8/4 N·m。140000000 末批迁移后双步长各 24/24，最差球距 RMS 3.37 mm，128 s 净漂移 8.52/8.24 mm。CPU 0 P99 11.48 µs。两套 CTest、53 项 Python、smoke、test_v7 和原始站立归档复现通过。证据 reference/rl-v7/interface/、run/v7bc-3mFTXs5d/，命令见 docs/V7-BC.md。下一步 python rl/v7_migrate.py "$z/reg" 后用新接口单种子驾驶。

## 2026-12-23 · V7 Phase A 归档单种子站立稳球、双步长曲线与驻车复核

D250。python rl/v7_a.py "$z/phase" 在 run/v7-ebx1BIF3 用种子 140000000 完成 921.6 万步。第一次第 100 批 JSON 序列化失败，修复后相同种子重跑，100 批权重相同。python rl/v7_report.py "$z/phase" reference/rl-v7/phase-a 归档。末批关探索双步长均 24/24，最差 RMS 3.40 mm，原地 128 秒位移 6.63 / 8.82 mm，满足门控。追加长测两档各有 4/6 超过 10 mm，末 24 秒仍有约 0.26° 俯仰抖动。见 docs/V7-A.md。python rl/v7_report.py 从冻结权重复现 62 次仿真，Python 53 项及 ServoV7 通过。按用户要求在此暂停，未启动 B/C、多种子或盲测。下次先运行 PYTHONPATH=build-rl:rl:tools python rl/v7_report.py。

## 2026-12-23 · V7-0 标定局部伺服并验证原生定步长采样与 GPU PPO

run/v7-ebx1BIF3。python rl/v61_verify.py 核对旧基线。python rl/v7_calibrate.py "$z/cal2" 选定 Kv=1、32 rad/s、阻尼比 0.9。python rl/v7_bench.py "$z/bench" 测得 256×128 双前向 P99 13.25 µs，GPU 更新短测 47593 步/s。原生 120、build-rl 137、Python 53 项及接口 smoke 通过。见 docs/V7-0.md 与 reference/rl-v7/cal。下一步按预注册跑单种子 Phase A。

## 2026-12-23 · V7 先固定从零 PPO 的控制边界和阶段门控

五项前置要求见 docs/V7-Plan.md。先做 V7-0，再跑一颗种子，报告 Phase A 后暂停。基线复核命令为 python rl/v61_verify.py。

## 2026-12-23 · 收口 V6.1 外环对照、复测说明和路线图

D250，结论见 [V6.1](docs/V61.md)。双频全网 PPO 比同频两参数对照在公开和独立挑战各多过两场，未稳定超过旧 V6。独立挑战 rl50 与 V2.1 同过 92/104，球距 RMS 为 6.67 和 4.53 mm。原地漂移降到 0.6 mm 以内，连续遥控仍会出界，未改默认和驾驶入口。仅回放已有手柄实录，未新做实物驾驶。V7 尚未开始。

run/v61-CNddcBHV/export.log 记录从 dbf6eb9 通过 git archive 导出后在本机重新构建 build-rl，使用原 MuJoCo 依赖，CTest 136/136。python rl/v61_verify.py 和 python rl/v6_verify.py 分别复现 48 和 192 场开发记录。validate.log 记录 53 项 Python 测试通过。19 张压缩表和六份权重逐字节核对完成。清理临时构建与已验证可再生回放，压缩训练日志，工作目录从 565 MiB 降到 90 MiB。保留日志和失败片段。下次复核先运行 PYTHONPATH=build-rl:rl:tools python rl/v61_verify.py，不能继续把 126000001～126000240 当成盲测。

## 2026-12-23 · V6.1-8 定位起步前推理长尾并独立复核极小输入处理

未改变正式构建。D250，主版本决策拍完整控制 P99 为 56.44 / 59.85 µs，未达 15 µs。按 docs/V61.md 的独立诊断运行 rl/v61_latency.py、rl/v61_tiny.sh 和 rl/v61_tracecheck.py，开发集 192 场双步长 31 列摘要相同，独立构建 P99 降至 12.14 / 10.70 µs。归档见 reference/rl-v61/eval/latency.tsv。下一步从 Git 导出目录核对复现。

## 2026-12-23 · V6.1-7 归档七方同场结果与独立道路配对得失

D250，原 8/4 N·m。python rl/v61_eval.py "$z" public、blind、special、half、timing，python rl/v6_report.py "$z/eval" "$z/report" 分组，python rl/v61_pairs.py "$z" 逐场配对。352 条公开、240 条独立、287 条专项和 29 条半步长共 6356 场，另有 518 场驾驶。rl50、rl100 在新挑战分别过 92、90 场，V2.1 过 92 场。126000001～126000240 已揭晓。python rl/v61_verify.py、python rl/v6_verify.py 及 53 项 Python 测试通过。见 docs/V61.md 第 7 节。下一步归档独立计时诊断。

## 2026-12-23 · V6.1-6 复核全部种子的飞智实录与出界轨迹

python rl/v61_eval.py "$z" manual 和 special，python rl/v61_pad.py "$z"。D250，518 场驾驶、2009 场专项。1 ms 实录 rl50 在 72.818 秒驶出场地，三颗均失败，rl100 三颗通过。128 秒驻车和 16 秒专项不能替代长程驾驶。见 reference/rl-v61/pad。下一步核对公开、半步长、独立道路和单核耗时。

## 2026-12-23 · V6.1-5 冻结双频三种子 PPO 并复核开发成绩和漂移

D250，run/v61-CNddcBHV。双频各 900 批，合计 43200 局。python rl/v61_spread.py "$z" 复核 768 场开发结果和 16 次驻车。1 ms 下六个模型合计没有救回同频 pd 的失分，退步 4 场。最大漂移 0.595 mm 以内，俯仰仍摆动。reference/rl-v61/train、spread 和 eval/freeze 已归档。后续 python rl/v61_eval.py "$z" public 和 manual，按冻结策略评测。

## 2026-12-23 · V6.1-4 核对七方评测与零补偿的逐拍一致性

run/v61-CNddcBHV 的 act-test.log、checks.log 记录双频各 6 场等价检查、35 场评分窗口预检和 53 项 Python 测试。零补偿时 22 列轨迹与两参数控制器完全相同。独立道路尚未运行。三种子训练后用 python rl/v61_eval.py "$z" prepare 封存，再复测。

## 2026-12-23 · V6.1-3 对照补偿正则并固定正式训练预算

python rl/v61_train.py "$z" screen，python rl/v61_dev.py "$z" screen。50 Hz 从 122500000 起配对 16 批，三个方案均过 33/48。加正则少完赛一场，41 场共同完赛中其球距 RMS 较大。结果见 reference/rl-v61/screen。正式训练使用 123000000、123100000、123200000，各 300 批，不加动作均值惩罚。命令为 python rl/v61_train.py "$z" 50 和 100，另运行 python rl/v61_dev.py "$z" final 复测每百批。

## 2026-12-23 · V6.1-2 对齐奖励和条件似然并预热双头价值网络

D250，python rl/v61_reward.py 验证两档积分、折扣与风险缩放。python rl/v61_warm.py "$z/warm" 使用 122010000 起的 384 局，每档增加 122020000 起的 96 局验证，50 Hz 风险解释方差 0.739，100 Hz 为 0.701。见 reference/rl-v61/warm。下一步核对 122500000 的 16 批正则开关对照和三种子双频训练。

## 2026-12-23 · V6.1-1 加入因果历史、静止约束和同源驾驶采样

D250。run/v61-CNddcBHV 内 native.log、core.log、all.log 记录接口自测、构建与测试。原生 120 项、build-rl 136 项、Python 53 项通过。零补偿与第 16 批逐拍一致。半步长最初用每毫秒末拍核对两拍积分有误，已按 0.5 ms 物理记录恢复速度。下一步 python rl/v61_reward.py，python rl/v61_warm.py "$z/warm"。

## 2026-12-23 · V6.1-0 分离纵向零偏、驻车摆动与混合路稳球

run/v61-CNddcBHV，D250，python rl/v6_verify.py 核对 192 场。python rl/v61_probe.py "$z/probe" 双步长 224 场标准混合路和 56 场回放。103100000 的 episode50 关闭纵向修正后原地漂移 51.77→0.33 mm，俯仰摆动仍有 0.293°。Python 53 项通过。见 docs/V61.md 和 reference/rl-v61。下一步加入因果状态、历史和静止约束，复核与第 16 批的等价性。

## 2026-12-23 · 收口 V6 外环对照与复现说明

[V6 报告](docs/V6.md)已完成。D250、8/4 N·m，保留 V2.1 参考整形、恢复和 500 Hz 底层。整局探索的 50 Hz 外环把决策拍完整控制 P99 从 110.60 降到 6.11 µs，但新挑战组少过 1 场，共同通过的 81 场平均球距 RMS 从 4.18 增到 5.60 mm。50 Hz 驻车漂移超过 50 mm，100 Hz 半步长飞智回放球距峰 153.25 mm。保留现有默认和试驾配置。没有新接实体手柄，也未启动 V7。

本轮 z=run/v6-base-08Lb5h0K。按报告配置环境后运行 python rl/v6_verify.py，当前工作树和暂存内容导出目录分别通过 192 场开发复现，复用本机 build-rl。核对 19 张压缩表、10809 条道路和专项记录及 666 条驾驶记录。清理约 257 MB 可再生数据，保留原始实录、失败轨迹和日志。V6 的独立样本已揭晓。后续复核先运行 PYTHONPATH=build-rl:rl:tools python rl/v6_verify.py，若要重算某组请在新目录运行 docs/V6.md 的公开复测命令。

## 2026-12-23 · V6-4 归档半步长临界场和单核推理时延

python rl/v6_eval.py "$z" half、timing，在 322 个工况上核对 2898 行。主步长上 episode50 独有的两场边界收益均未稳定复现。16 条标准混合路两个频率与原生 V2.1 均通过。CPU 0 决策拍完整控制 P99 为 6.11、5.37 和 110.60 µs。见 reference/rl-v6/timing.tsv。下一步检查归档复测和文档。

## 2026-12-23 · V6-4 归档独立 240 场道路的一次性评测

python rl/v6_eval.py "$z" blind 和 python rl/v6_report.py "$z" "$z/report" blind 核对 2160 行。V2.1 分层通过 101、86、19，episode50 为 101、85、20，未稳定胜出。107000001～107000240 已揭晓，后续不得作为未见样本。见 reference/rl-v6/blind-groups.tsv。继续半步长、单核和复现核验。

## 2026-12-23 · V6-4 分离整局参数探索与后续全网 PPO 的贡献

python rl/v6_credit.py "$z" "$z/credit" 在相同主步长开发集做 288 场配对。第 16 批仅两个球反馈系数生效，六组均过 34/48。继续训练到第 32 批，一场救回一场退步，通过数没变。权重未回选，证据见 reference/rl-v6/credit。继续等待一次性留出和半步长评测。

## 2026-12-23 · V6-4 对齐公开 352 场并归档分层得失

python rl/v6_eval.py "$z" public 和 python rl/v6_report.py "$z" "$z/report" public 核对 3168 条同场结果。V2.1 与旧表一致。episode50 常规 154/156、挑战 135/156、边界 28/40，挑战和边界共救回五场、丢两场，未减少提前终止，平均稳球精度下降。见 reference/rl-v6/public-groups.tsv 和 docs/V6.md。继续 half 与已封存的 blind。

## 2026-12-23 · V6-4 核对五档高度、双质量模式和扰动

python rl/v6_eval.py "$z" special 和 python rl/v6_report.py "$z" "$z/report" special 共核对 2583 场，含 M3、M4、急停、双向 S 弯及 E1 恢复。整局探索、蒸馏、蒸馏后 PPO 的两个频率代表均通过 M3 和 M4，原逐拍从零组未达标。复核见 reference/rl-v6/special-groups.tsv。下一步核对 352 场公开道路并运行 half。

## 2026-12-23 · V6-4 复核连续驾驶、飞智实录与驻车漂移

python rl/v6_eval.py "$z" manual 和 python rl/v6_report.py "$z" "$z/report" manual 完成 666 次回放、809 个停车窗。见 reference/rl-v6/manual。episode50 在 1 ms 下驻车漂移 51.77 mm，episode100 半步长回放峰值 153.25 mm。未新接手柄，保留原实录与运行目录关键轨迹。下一步复核 special、public。

## 2026-12-23 · V6-3 冻结三种子双频开发结果与独立道路清单

D250，追加 3456 局完成。python rl/v6_cost.py "$z" episode 和 python rl/v6_dev.py "$z/data" "$z/freeze" 核对 2304 场双步长结果。整局探索组主步长六份权重均过 34/48，V2.1 为 35/48。python rl/v6_eval.py "$z" seal 冻结 8 份中位模型及 107000001～107000240 留出，核对 18750 个历史工况键。归档见 reference/rl-v6/freeze。下一步 python rl/v6_eval.py "$z" public 和 manual，另做专项、半步长、单核及一次性独立评测。

## 2026-12-23 · V6-3 配对训练两档外环并接入连续驾驶回放

D250。python rl/v6_train.py "$z/data" 在三颗种子 103000000、103100000、103200000 上完成 50 和 100 Hz 的两条主线。python rl/v6_cost.py "$z" data 核对 4608 局、4681707 拍，见 reference/rl-v6/data-cost.tsv。主线从零组逐拍探索未稳定学会纠偏。追加 python rl/v6_episode.py "$z/episode"，保留 run/v6-base-08Lb5h0K/interrupted-100-103100000，投影后从原种子重跑。build-rl CTest 135 项、追加 OuterV6 与 Python 53 项通过，驾驶预检 84 局。接下来用 python rl/v6_dev.py "$z/data" "$z/freeze" 核对全部 24 份权重。

## 2026-12-23 · V6-2 核对双频标签、策略推理与奖励方向

run/v6-base-08Lb5h0K 下 python rl/v6_pool.py "$z/data" 完成 101000000 起的 144 场双频示范，开发从 102000000 起另取 48 场。python rl/test_v6.py 验证标签对应 10 ms 后的交付、两档原生推理与 PyTorch、镜像、零更新概率比、失败与跟踪各项惩罚。脚本中的人工参数只测接口。清单见 reference/rl-v6。下一步依照 docs/V6.md 从零与蒸馏配对训练。

## 2026-12-23 · V6-1 量化隔拍保持损失并保留双频对照

D250 双步长，python rl/v6.py "$z/hold.tsv" 的 228 条观测见 reference/rl-v6/hold.tsv。1 ms 的 48 场从 45 降到 43，球距 RMS 均值从 4.14 增至 6.32 mm，100 Hz 逐帧核对通过。构建后 build-rl CTest 134 项和 Python 53 项通过。下一步验证观测、奖励、标签与训练输入。

## 2026-12-23 · V6-0 拆出公共伺服并核对 V2.1 逐拍回放

D250、mpc21 recovery。run/v6-base-08Lb5h0K 中 python rl/v6_reference.py 分别生成 before.tsv、after.tsv，cmp 一致。9 条探针和 12 条平地双步长共 42 条摘要见 reference/rl-v6/equivalence.tsv。smoke、原生构建和 CTest 120 项通过。python rl/v41_dual.py "$z" dev 生成的 1248 行 full.tsv 与上轮压缩归档解压后一致。下一步按 docs/V6.md 对比 50 与 100 Hz 保持。

## 2026-12-22 · 归档 V4.1 两条路线的公开、独立与专项结果，交接 V6

[双路线报告](docs/V41-Dual.md)完成。D250、8/4 N·m，84100001～3 的 DAgger、16 批 PPO 分别开关驻车修正，对照 V2.1。公开常规、挑战、边界的通过中位数 D quiet 为 154/156、129/156、22/40，P quiet 为 154、130、23。新道路 93000001～93000240 两者分别为 102/104、88/104、19/32 和 102、87、18，V2.1 为 101、91、20。新驾驶 93200000～93200023 全部完赛。P quiet 三颗种子驻车漂移 31.6、135.2、92.3 mm，后两颗超过 50 mm。两条路线后两颗种子均在 630 mm 线密度高速转弯失分，运动档 0/4。保留 dagger41-quiet 试驾，不替换默认控制器。未重训，未新增真人手柄实驾。

在 run/dual-LDQ228lj/ 完成 python rl/v41_dual.py "$z" dev、public、special、half、blind 以及 python rl/v41_drives.py "$z" manual 和 restart。独立样本只测一次。按报告脚本归档到 reference/rl-v41-dual/，逐场核验 13247 条道路及专项结果，另有 26 条 M3 临界场复核。导出暂存区复用本机 build-rl，21 项摘要和清单逐字节复核，驾驶单测 5 项与 Python 53 项通过。E6 历史版 41ca13e 复核表一致。清理约 985 MB 可再生逐帧输出，保留原始指令与故障片段。日志见 export-verify.log、main-road.log、new-test.log 和 idle-latency.log。

下次可从 V6 外环接口开始，尚未启动训练。先用 PYTHONPATH=build-rl:rl:tools python rl/v41_dual.py "$(mktemp -d run/v6-base-XXXXXXXX)" dev 复核。V4.1 留出集已揭晓，V6 泛化另抽新样本。

## 2026-12-22 · 定位飞智实录混合坡顶偏球，补充平地与入弯扰动对照

D250，种子 0，python rl/v41_corner.py run/dual-LDQ228lj/corner。60 场跑满，D1 quiet 半步长峰值 97.83 mm 出现在约 30.37 秒，左轮短暂离地，驻车反馈已退出约 30 秒。两条微调入弯路径超过 100 mm 评分线，均未碰框。见 docs/V41-Corner.md 和 reference/rl-v41-dual/corner.tsv。下一步汇总 python rl/v41_dual.py run/dual-LDQ228lj public 等已启动任务，留出清单不重复运行。

## 2026-12-22 · 验证光幕失效窗口并冻结 V4.1 双路线清单

D250，92100000。python rl/v41_fault.py run/dual-LDQ228lj/fault 的 648 场失效与 54 场对照均跑满，最大局部球距 28.18 mm。原生、桌面、采样 CTest 分别通过 119、123、133 项，Python 53 项，新增 test_scan_outage 另测通过。见 docs/V41-Fault.md 和 reference/rl-v41-dual/fault.tsv。旧开发 576 场道路和 288 场驾驶关闭修正后复现，PPO 打开修正有两颗种子驻车超出 50 mm。本次不重新训练或回选。python rl/v41_unseen.py run/dual-LDQ228lj 生成 240 条道路和 24 条驾驶，封存 SHA-256 e432d84497661776f73221baef4dd7e8eea184fcd3bbea8f27cc20f74f7bf34e，仍在跑独立复核。下一步 python rl/v41_corner.py run/dual-LDQ228lj/corner。

## 2026-12-22 · 开放 V4.1 PPO 原生驾驶与驻车反馈，核对四路力矩和回放

D250，84100001，16 批 PPO 沿用 ppo-16-0.npz。python rl/v41_replay.py run/dual-LDQ228lj 对齐 Xbox、运动档、飞智和键盘各 4 种配置。16 次重新积分一致，采样器和原生程序四路请求与实发力矩最大差 5.01×10⁻¹² N·m 以内。运动档仍有跟速及停车失分。build、build-ui 分别通过 119/119、123/123。两种 quiet 均经 ROS 键盘节点验证，最低一秒 58 和 55 FPS，实时倍率约 1。未新增真人手柄试驾。证据见 reference/rl-v41-dual/{native,gui}.tsv 和 run/dual-LDQ228lj/ppo-test.log。下一步 python rl/v41_fault.py run/dual-LDQ228lj/fault。

## 2026-12-22 · 接入独立 ROS 2 键盘桥，超时和重置后清空驾驶指令

D250，默认种子 0。bash tools/ros2-drive.sh --controller mpc21 --stabilization recovery --terrain arena --duration-s 17，另一个终端 bash tools/ros2-drive.sh keys。通过伪终端发送实际节点按键，本机 XKB 配置首发间隔 400 ms、重复间隔 25 ms。7 种指令、停发、关闭节点和无 ROS 回放通过，RTX 5080 平均 59.41 FPS、最低一秒 54、实时倍率 0.999995。DAgger 窗口暂停和重置时不沿用旧指令，终止桥后归零。build 与 build-ui 构建、CTest 119/119 和 123/123、reference/smoke.cpp 通过。日志在 run/dual-LDQ228lj/{kbd-check,ros2,pause2}.log。下一步用同样命令换 PPO 和 DAgger 复测。

## 2026-12-22 · 当日收尾与下次起点

- **V4.1 试驾**用 `dagger41-quiet`，权重仍为种子 84100001。重放飞智手柄指令，停车横滚 RMS 从 0.314° 降至 0.046°，球距 RMS 从 1.40 增至 1.46 mm。24 条新指令下有一个短停车窗达 2.44 mm。运动档跟速和第三颗种子的长时漂移仍需关注。修正后未重新人工动态试驾。见[驻车报告](docs/V41-Idle.md)。
- **V5 已结束开发对照**。主步长六份策略与 V2.1 均通过 69/96，未扩训，没有进入公开验收。默认控制器、E6 结果与历史权重不变。
- **换机复核**从 `f7d756e` 导出已提交的工程，复用本机 MuJoCo 依赖，独立构建无窗口程序。基线、E6 和 V5 文件摘要、V4.1 三份模型及飞智实录 7675 条指令均核对通过。CTest 118/118，重新积分 127920 帧与归档 SHA-256 一致。日志在 `run/close-Xn4rbz8n/`。桌面版沿用当天 122/122 和 RTX 5080 窗口记录。
- **存储**清理前后 `run/` 约为 6.59 和 4.95 GiB。两次手柄实录和实验大文件已压缩、逐文件对比并校验。288 份旧开发轨迹重跑后状态和决策完全匹配，保留两类异常起点的片段，抽取索引第一行重建的文件哈希相同。详见[本机存档和恢复方法](docs/Restore.md)。本节之前的历史命令指向实验当时的目录。
- **下次先做 [V4.1 双路线复测](docs/V4-Plan.md#v41-双路线复测)**。驻车修正只在 DAgger 上完成了验收。先用下方命令复现主模型，再对三组配对的 DAgger 和第 16 批 PPO 分别开关驻车修正，补齐 PPO 原生试驾与回放。两边的道路、连续驾驶、驻车和独立泛化结果都齐了再讨论 V6。PPO 驻车修正、重新训练和新一轮同场测试均未执行。
- **同阶段增加无手柄驾驶**。本机已确认 ROS 2 Jazzy 的 `teleop_twist_keyboard` 可执行文件存在。按 [V4.1 计划](docs/V4-Plan.md#v41-双路线复测)接入可选的速度指令桥，实测按键重复、超时停车、断连和确定性回放。今天只记录计划，尚未接入或实测。

在已构建的 TrayBot-C 目录下复测本轮归档。新机器先按仓库首页运行 `bash restore.sh`。

~~~bash
z=$(mktemp -d run/closing-check-XXXXXXXX)
./build/traybot drive --controller dagger41-quiet --headless --hardware d250 --terrain arena \
  --inputs reference/rl-v41/idle --duration-s 127.92 --dt-ms 1 --out "$z/drive" >"$z/drive.log" 2>&1
awk -F '\t' -v file="$z/drive/replay.bin" '$1=="dagger41-quiet" && $2==1 {print $NF "  " file}' reference/rl-v41/idle/native.tsv | sha256sum -c -
~~~

## 2026-12-22 · 开放 dagger41-quiet 手柄试驾并将驻车摆动加入原生回归

D250 原手柄记录按 docs/V41-Idle.md 复放，1 ms 和 0.5 ms 停车横滚 RMS 分别为 0.046° / 0.040°，主步长球距 RMS 1.46 mm，原版 1.40 mm。动态全程球距峰值仍有 92.14 / 97.83 mm。原生回放 127920 帧逐字节一致，摘要和前后对比图见 reference/rl-v41/idle。清理了可重建的重复轨迹，保留 run/v41-gamepad-s80MbZqH/drive 用户原始记录。原生和窗口 CTest 118/122 项各自全过，训练版相关复测 9 项通过。run/quiet-p0QsLWne/window 中位手柄验证 RTX 5080 平均 60.05 FPS，最低连续一秒 59 FPS，实时倍率 0.99999。未做新动态人工试驾。复测命令 SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x37d7/0x2502 ./build-ui/traybot drive --controller dagger41-quiet --hardware d250 --terrain arena --input gamepad。

## 2026-12-22 · 减轻 V4.1 驻车小幅摆动并验证再起步和道路回归

D250 三份冻结权重 84100001～3，按 docs/V41-Idle.md 运行 python rl/v41_quiet.py "$z/verify.tsv" .25,.20、v41_rest_eval.py、v41_restart.py。run/quiet-p0QsLWne 与 reference/rl-v41/idle 留有逐场结果。实录末 24 秒主模型俯仰和横滚 RMS 0.051° / 0.046°，球距 RMS 1.459 mm。432 场逐场得失为零，第三颗 128 秒净漂移增至 42.6 mm。新指令 216 个停车窗中 1 个球距 RMS 高于 2 mm。训练版 CTest 132 项、V4.1 自测 5 项、Python 工具 53 项、接口自测通过。下一步用原生程序重放 reference/rl-v41/idle 及验证窗口。

## 2026-12-22 · 复现 V4.1 实录低频摆动，增加驻车双轴测量和反馈消融

飞智手柄标准档种子 0，原局 run/v41-gamepad-s80MbZqH/drive 由人工退出。按 docs/V41-Idle.md 用 python rl/v41_idle.py "$z/probe" 重放并做 32 组消融，见 run/quiet-p0QsLWne/probe 及 reference/rl-v41/idle。末 24 秒双轴 0.180° / 0.314°，V2.1 为 0.065° / 0.068°。静止调弱球速和球位有改善，去掉球速会碰框。下一步用同一入口检查小误差反馈，目标各轴 ≤0.10° 和球距 RMS ≤2 mm。

## 2026-12-22 · 配对复测 V4.1 PPO 微调，保留联合 DAgger 试驾

D250，见 docs/V41.md 末节、run/v41-aFUdMUBF 和 reference/rl-v41/ppo*。84100001～3 三份模型分别微调 16 批，训练随机数 89010000 + 1000 × 模型序号 + 批号。奖励探针 240 行复跑一致。两个步长道路均 44/48、标准驾驶合格 12/20、运动 0/4，24 场驾驶全部完赛，逐场得失为零。运动档最坏球距收益在半步长反转，第二颗种子驻车 105.9 / 115.3 mm 超过 50 mm。单独重标后主步长驻车改善，仍未增加通过数。停止扩训，不更换默认配置，V6 未启动。按文档设置环境并新建 z 后，可用 python rl/v41_sanity.py "$z/sanity" reference/rl-v41/start/start-{3..5}.npz 复核。下一项建议优先实驾复查转向和停车。

## 2026-12-22 · 接入可独立选择的 V4.1 手柄试驾并校验回放模型

D250 试驾入口 dagger41 固定种子 84100001，不改原手柄指令和默认配置。按 docs/V41.md 原生试驾命令重放 60 秒驾驶场和 90 秒运动档，1 ms 球距峰值 9.77 / 62.57 mm，驾驶场半步长 9.04 mm。运动档回放逐字节一致，摘要见 reference/rl-v41/native.tsv。run/v41-aFUdMUBF/live 为 15 秒中位输入窗口，RTX 5080 平均 59.10 FPS，最低连续一秒 52 FPS，实时倍率 1.0000。动态手柄只重放实录。CTest 原生 118、窗口 122、训练相关复测 6 项通过。下一步按文档用 python rl/v41_sanity.py "$z/sanity" "$z/start"/start-{3..5}.npz 检查奖励。

## 2026-12-22 · 抑制首帧前移并冻结三份 V4.1 学生，归档独立驾驶和道路复核

[启动校准与复现命令](docs/V41.md)。种子 84100001～3 的 start-3～5 双步长均原道路 44/48，驾驶 24/24 完赛，标准档完整合格 12/20，运动档跟速仍超标。128 秒驻车漂移均小于 13 mm。新指令 88000000 起各跑满 48/48。新道路 88100000 起通过 45、44、44，原学生 45。第二颗多一次碰框。原模型保持不变。证据在 reference/rl-v41 与 run/v41-aFUdMUBF，联合训练单测 5 项通过。下一步只做小规模 PPO 对照，不用追加集回选。

## 2026-12-22 · 联合训练三份 V4.1 学生，对齐运动档教师参考并检查跟速

D250 200 Hz、种子 84100001～3，五轮联合 DAgger。run/v41-aFUdMUBF 中 match、second、third 和 balance/eval 详见 [训练命令及判据](docs/V41.md)。1 ms 下两档跟速增益都达到三份道路 44/48、驾驶 24/24 完赛。启动后 128 秒净位移最差 72～78 mm，超过 50 mm，未更换模型。原生 118、训练构建 131、Python 工具 53、联合训练 4 项和接口自测通过。下一步补启动样本并做完整半步长复核。

## 2026-12-22 · 固定 V4.1 联合训练判据，定位过槽后的转向退化

D250、200 Hz 冻结主模型。python rl/manual.py aligned 复现 240 局，逐字节一致。python rl/v41_probe.py 在 run/v41-aFUdMUBF/probe 留下 180 次接管诊断与原始失败轨迹。两款纠偏模型左右槽双步长均提前终止，6 秒后仅接管差动则 8/8 跑满，最大横移 0.338 m。工具测试 53 项通过。[方案与复现](docs/V41.md)。下一步做联合 DAgger 的驾驶与过槽开发筛查。

## 2026-12-22 · 验证 V4 连续驾驶纠偏的收益与过槽退步，保留冻结学生

[驾驶结论和复测命令](docs/ManualSuite.md)。run/manual-u9QxV4C4 下用 python rl/manual_train.py 分别生成 tune 和 memory（后者带 --replay），每组 144 局、种子 82000199、RTX 5080。两组均从修复估计器的 D250、200 Hz、bounded-1249002 起步，无 PPO。新指令种子 83000000～83000047，python rl/manual_check.py $z 复测 7 份模型共 336 局。原学生完赛标准 21/24、运动 1/24，纠偏两版均为 24/24、24/24，但运动档同过稳球与跟踪等门槛仅 1/24。开发道路 1 ms 通过 44 → 39 或 42，local/07、08 都新增提前终止，不替换原模型。原 352 场和历史留出未用于本次训练或筛选。

模型及逐场数据在 reference/manual-1，训练输入与独立复核指令的哈希、6 份候选权重均已核验。下一条复测命令为 python rl/manual.py aligned 新输出目录。后续需要联合检查急转、停车及过槽，新的泛化结论需另抽指令。V6 未启动。

## 2026-12-22 · 归档 V1 至 V5 双步长驾驶横评及运动档接管结果

已跑完 manual-1 的 720 局原配置与 240 局修正估计器对照，见 docs/ManualSuite.md 与 reference/manual-1。D250 标准档 V2.1 和修复后 DAgger 都完赛 20/20、合格 10/20，缺项为速度 MAE 超过 0.10 m/s。运动档两者都没有合格局，V2.1 完赛 4/4，学生 1/4。原生 CLI 复核 90 秒运动档的 V1、V2、V2.1 指标一致。下一步在独立生成的指令上试验连续驾驶纠偏，保留道路开发集与驻车复核。

## 2026-12-22 · 修复 DAgger 驾驶入口的球状态估计并兼容旧回放

D250 标准档 60 秒 Xbox 指令不变，V4-DAgger 仍用 1249002。只恢复训练期光幕与托盘 IMU 融合，1 ms 球距峰值 190.27 → 12.86 mm，0.5 ms 为 161.43 → 12.36 mm。去掉原指令整形则为 104.18 mm。V2.1 和 V4 原有指令整形均保留。[诊断和复测命令](docs/ManualSuite.md)。run/manual-u9QxV4C4 中 legacy 与 fixed 均通过 replay --verify 和 replay.bin 字节比较。

build、build-ui、build-rl 重建后 CTest 分别通过 118、122、131 项。build-ui/traybot drive --controller dagger --terrain arena --input gamepad --duration-s 15 --speed 1 在 RTX 5080 上平均 60.05 FPS，最低连续一秒 59 FPS，实时倍率 1.0000。实时窗口摇杆全程中位，动态核对用既有实录。下一步核对运动档及长测。

## 2026-12-22 · 冻结连续驾驶回归清单并验证指令与影子教师隔离

D250 手柄旧基线用 python rl/drive_compare.py $z/base 复跑，65 行与 reference/drive-dagger/policies.tsv 相同。新增 [manual-1](docs/ManualSuite.md) 共 24 场，两份手柄输入、倒车、反复变速换向、128 秒驾驶和驻车，合成种子从 81000000 起。1 ms 和 0.5 ms 均不改执行时钟或原始指令。复现目录 run/manual-u9QxV4C4。

python rl/test_manual.py 通过 3 项。首次挂影子教师误切换学生的估计器，已隔离并逐拍验证。原生 CTest 118 项、Python 工具测试 53 项及 reference/smoke.cpp 通过。下一步用 python rl/manual.py eval $z/all 复核 15 份策略，另单测估计器差异。

## 2026-12-22 · 手柄失稳复现和冻结模型横评

实物 Xbox 操作 D250 仿真，标准档、830 mm、种子 0，取前 60 s 输入。主模型在 32～39 s 俯仰峰峰值 58.22°、横滚 43.99°，主频约 0.86～1.00 Hz。球距峰值 190.27 mm，V4 PPO 在 43.595 s 碰框。只保留前进变速、移除转向并换成平地，主模型仍在 20.543 s 碰框。原先的高频检查和预设轨迹不能保证驾驶稳定。V2.1、V3-D 和六个 V5 在这段实录上球距峰值 6.03～7.91 mm。没有改变模型和原验收。尚未确定振荡反馈路径，未重训。

[报告和命令](docs/ManualDrive.md)。运行 tools/drive_oscillation.py 和 rl/drive_compare.py，65 次仿真见 reference/drive-dagger。CLI 与训练构建两条入口的 10 组对照均一致。原始记录在 run/dagger-pad-KvODu5uw/live 与 preview，清理了可重建的复跑逐帧文件。训练构建 130 项、Python 53 项、E6 汇总复核通过。复测用 `PYTHONPATH=build-rl:rl:tools python rl/drive_compare.py "$(mktemp -d run/drive-XXXXXXXX)/models"`。

## 2026-12-22 · DAgger 手柄试驾

桌面和无窗口 drive 都能选择冻结的 V4-DAgger 1249002，200 Hz 直接输出四路请求。按现有档位对摇杆指令做加速度和加加速度整形，原始输入独立记录。没有修改权重、旧评测和默认控制器。

执行 `gamepad start`，确认 Windows Xbox 已连接，再用 `./build-ui/traybot drive --controller dagger --hardware d250 --terrain arena --input gamepad --drive-profile standard`。本次记录在 run/dagger-pad-KvODu5uw/live，145.563 s 后手柄已断开，正常退出以保存原始指令。RTX 5080 平均 60.008 FPS，任意连续一秒最低 59 FPS，实时倍率 1.0000。preview 的 6000 帧重积分无差异。两档输入处理都能暴露碰框，实驾还观察到明显的低频摆动。原生 118、桌面 122、Python 53、smoke 通过，包括新加的 16 s 手动转向、力矩保持和回放用例。接口通过不代表手动稳定。

## 2026-12-22 · V5-3 完成双步长闭环对照和 128 秒漂移归因

V5 开发验证结束。D250 8/4 N·m，mpc21 recovery，76000000 与 76100000 段 96 场。1 ms 时六份 V5 与 V2.1 同过 69 场，V3-D 过 68 场。0.5 ms 常驻 67/70/67，门控与原版均 69。无新增终止，也没有救回提前终止局。128 秒驻车常驻 −623/+416/+283 mm，主要来自纵向偏好。门控为 0 mm。未达到至少两颗种子双步长均净增且驻车不退步的扩训条件，未跑公开或新盲测，未切换默认控制器。V6 未开始。

运行 python rl/v5_eval.py "$z/paired" "$z/review" "$z/dev/dev.jsonl"、v5_summary.py、v5_response.py 和 v5_drift.py，命令与数字见 [报告](docs/V5.md)。run/v5-DnRzsHwT 下保留 paired 和 review 的记录及失败片段，清掉已验证可再生的价值训练张量与临时构建。干净目录 bash restore.sh 通过 118 项。训练构建用环境内的 pybind11 3，130 项通过，Python 53 项和 smoke 通过，E6 原表不变。抽测归档模型 48 场逐项一致。下次复核在文档环境中执行 `python rl/v5_summary.py reference/rl-v5/scores.tsv "$(mktemp -d run/v5-XXXXXXXX)/summary.tsv"`。

## 2026-12-22 · V5-3 冻结三组常驻和门控 PPO 末批模型

D250 100 Hz，三颗训练种子 75000000、75100000、75200000。python rl/v5_train.py "$z/paired" 完成 4,608 局，耗时 305 秒。六份首批权重重复训练一致，末批推理误差 < 2e-5。python rl/v5_dev.py "$z/dev" 核对预热、验证、PPO、开发共 3,024 个工况，未发现种子或镜像输入重合。保存工况、末批权重、更新表于 reference/rl-v5。下一步关闭探索核对 96 场和长驻车。

## 2026-12-22 · V5-2 验证探索概率、奖励方向与双头价值预热

独立高斯与平滑组均 52/60，前者站立扰动小。固定轨迹自检通过。72000000 起 480 局训练，73000000 起 144 局核对，任务/风险解释方差 0.760/0.866。运行 rl/v5_scan.py、v5_sanity.py、v5_pool.py、v5_value.py，见 docs/V5.md。run/v5-DnRzsHwT/samples、value 和 reference/rl-v5 留证。rl/test_v5.py、Python 53 项通过。下一步以 critic.pt 跑三组配对。

## 2026-12-22 · V5-1 扫描八个冲击相位，选用 100 Hz 高层反馈

python rl/v5_phase.py "$z/phase2" 共 256 场，记录在 run/v5-DnRzsHwT/phase2 和 reference/rl-v5。初次用平地做台阶对照在起步时已分离，改用同类后移障碍定位，验证探针不抢跑。100/50/25 Hz 实发延迟中位数 19/25/39 ms，均过 48/64。下一步对照探索、奖励和价值预热。

## 2026-12-22 · V5-0 验证高层三路调节与零输出等价

D250 8/4 N·m，mpc21 recovery，开发 920100 段及 70100000～008。先复现 E6 Tables 和驻车。run/v5-DnRzsHwT 下 prior、zero、authority 见 docs/V5-E0.md 命令，114 场轨迹及评分一致，342 次半幅脉冲均保留。原生 118、训练构建 130、Python 53 项和 smoke 通过。下一步 python rl/v5_phase.py "$z/phase"。

## 2026-12-22 · E6 收口，归档零指令站立复测

D250 标称高度 830 mm，8/4 N·m，1 ms，平地种子 0。六组各连续站立 128 秒。V2.1 无纵向位移，纯 BC 前移 791.9 mm，DAgger 三颗种子 1249001～3 分别前移 70.7、294.7、352.0 mm，PPO 前移 350.8 mm。主学生和 PPO 从第 32 秒起，连续六个 16 秒区间均有净前移。末秒速度达标仍可能累积位移。偏差方向的成因尚未验证，详见[站立复测](docs/V4-E6.md#零指令站立为什么还会前移)。当前阶段到此结束，未改冻结权重、控制器、物理参数或验收门槛，下一轮算法待讨论。

在 [E6 复测环境](docs/V4-E6.md#复核与重建)中，令 z 为 run/e6-close-A1JySElA。执行 `python -I -S rl/e6_verify.py` 重建分层表，与归档逐字节一致。执行 `python rl/e6_stand.py --out "$z/stand.tsv" > "$z/stand.log" 2>&1`，六组与 run/stand-check-2PCw5TDV 的首次诊断一致。Python 53 项测试通过。下次复测可在新目录运行同一命令，再用 `cmp "$z/stand.tsv" reference/rl-e6/special/stand.tsv` 核对。

## 2026-12-22 · E6-G 汇总六方同场对照并提供离线成绩复核

[完整报告](docs/V4-E6.md)与[分层明细](reference/rl-e6/Tables.md)已归档。D250 8/4 N·m，1 ms。公开、留出两批挑战组中，V3-D 相对 V2.1 分别净增 3、1 场。PPO 相对 DAgger 分别少 4、1 场，留出边界组提前终止从 8 次降到 5 次，均过 18/32。保留 V2.1 作稳球参照和 1249002 学生作独立控制基线。PPO 只有一组配对训练随机数，未扩训或改默认设置。实物和 GUI 未测，本轮为同场离线仿真。

用 python -I -S rl/e6_verify.py > "$z/final.md" 2> "$z/final.log" 和 cmp "$z/final.md" reference/rl-e6/Tables.md 核对，干净目录复核也一致。TB_COMPILE_JOBS=6 bash restore.sh 干净构建 118/118，训练桥 CTest 129/129、Python 53/53。run/e6-Km6dm4UF 保留摘要、日志和失败片段，删除 19.13 GiB 临时数组。下次从 python -I -S rl/e6_verify.py 开始，完整重建命令见报告。240 场仅作已知回归，后续不作独立验证。

## 2026-12-22 · E6-F 归档首次独立留出 240 场六方结果

冻结提交 ddf36f2 后仅执行一次 python rl/e6_run.py blind --out "$z/blind"，再运行 python rl/e6_report.py blind --source "$z/blind" --out "$z/holdout"。核验清单、模型哈希、1440 个唯一方案与工况配对和逐拍评分。六方常规都过 103/104，挑战依次 89、88、90、91、90、89 /104，边界 20、20、21、20、18、18 /32。PPO 在边界比主学生少 3 次提前终止，未净增通过数。表见 reference/rl-e6/blind。留出集已揭晓，后续不再作为盲测。下一步按 docs/V4-E6.md 核对分层与配对结果并交接。

## 2026-12-22 · E6-E 在首次运行前冻结留出清单、输入哈希与去重检查

运行 python rl/e6_blind.py --out "$z/freeze-final" 并在归档中调用 frozen() 核对清单与文件哈希。按 13 类各 8 场取常规、挑战各 104 场，边界 32 场，传感器种子 60000001～60000240。与已归档及重建的 19730 种输入比对，无重复，已包含 E4 追加 96 场。生成器与冻结摘要见 reference/rl-e6/freeze.json。未运行留出仿真。下一步仅执行一次 python rl/e6_run.py blind --out "$z/blind"。

## 2026-12-22 · E6-D 验证高度、载荷模式、制动、转弯、长期漂移和单核时延

在 $z 下分别执行 python rl/e6_special.py special --out "$z/special"、long --out "$z/long"、latency --out "$z/latency2"，用 python rl/e6_report.py special --source "$z/special" --out "$z/special-results" 和 python rl/e6_special.py analyze --source "$z" --out "$z/recheck" 提取指标。六方各过 M3 30/30，M4 十种组合均 20/20（种子 0～19，要求每组至少 18），急停 13/13，双向 S 弯 26/26。各跑 5 场 128 秒无重置长测均完赛，学生、PPO 站立前移 0.295、0.351 m。默认高度 V2.1 抽查 3 局与 CLI 一致，E1 的 V2.1 窗口匹配，补残差计时后 352 场门控成绩不变。CTest 118 和 129 项以及 Python 53 项全过。证据见 reference/rl-e6/special。下一步 python rl/e6_blind.py --out "$z/freeze-final" 先校验留出集。

## 2026-12-22 · E6-C 核查全部得失场次和标准混合路的半步长敏感性

python rl/e6_run.py half --source "$z/public" --out "$z/half" 后运行 python rl/e6_report.py half --source "$z/half" --out "$z/half-results" --base "$z/pub"。只把积分步长改为 0.5 ms。31×6 场逐拍核对通过。16 条标准混合路六方两档全过，主学生 4.276→4.258 mm，PPO 4.502→4.506 mm。15 场得失局里 V2.1、学生、PPO 分别有 3、4、2 场翻转，保留 1 ms 正式结果和原始窗口，见 reference/rl-e6/half/sensitivity.tsv。下一步 python rl/e6_special.py special --out "$z/special"。

## 2026-12-22 · E6-B 归档公开组六方成绩与同频、纯 BC 和三种子对照

在 $z 运行 python rl/e6_run.py public --out "$z/public" 和 python rl/e6_report.py public --source "$z/public" --out "$z/pub"。D250、1 ms、原清单和评分窗口。10 组各跑 352 场。V1、V2、V2.1、V3-D 与归档逐字节一致，逐拍指标和原生评分吻合，Python 53 项通过。六方常规均 154/156，挑战依次 132、128、134、137、138、134 /156，边界 28、27、26、26、24、24 /40。PPO 在挑战组相对主学生丢 4 场，未救回。详见 reference/rl-e6/public。下一步 python rl/e6_run.py half --source "$z/public" --out "$z/half"，对照三方得失涉及的全部 15 场与 16 条标准混合路。

## 2026-12-22 · E6-A 校验六方同场入口和冻结权重

在 run/e6-Km6dm4UF（下文记为 $z）用 python rl/eval_v4.py --run reference/rl-e4b --e4b 400 --out "$z/base" 复现原开发表。python tools/course.py --controller mpc21 --exe build/traybot --jobs 16 --tmp "$z/tmp" --out "$z/cli" 后运行 python rl/e6.py --out "$z/check" --cli "$z/cli/cases.tsv"。D250、8/4 N·m、1 ms，352 场与 CLI、V2.1 旧表逐字节一致，四组各 48 场开发记录匹配。核验字段、种子 1249001～3 等模型校验值见 reference/rl-e6。原生与训练桥 CTest 118/118、129/129，接口自测与 53 个 Python 测试通过。下一步用 python rl/e6_run.py public --out "$z/public" 重跑公开组，留出组未启用。

## 2026-12-22 · E4-B 结束，分别保留强化学习与模仿学习模型

D250、200 Hz、冻结学生 1249002。按 [E4-B](docs/V4-E4B.md) 在 run/e4b-yLV56Lz3 执行 `python rl/ppo_v4.py --e4b --updates 400 --out "$z/paired" > "$z/paired.log" 2>&1`，种子 1501000，训练工况从 1570000 起。弱、中两组各 8000 局，合计 38,708,136 拍。每 100 批按文档复测，末次弱锚定两档都过 43/48，中锚定 43/48、44/48，冻结学生 44/48、44/48。开发局全部完赛。中锚定正常步长在 disturb/11 速度 MAE 达到 0.10227 m/s，超过 0.10。回报改善的约 61%～65% 来自起步前两秒，过障收益不稳定，未达到追加验证条件。各场得失、权重、抖动和训练结果见 reference/rl-e4b。保留 medium/ppo-0400.npz 作为 PPO 参照，默认控制器未动。

已复测归档末次两档成绩、力矩与频谱，匹配原结果，训练失败抽查 14 条逐拍一致。复核价值预热配置 1520 局，重建首尾批 80 条轨迹，重训 Critic 权重与验证表完全一致后清理中间数组。接口自测、原生 118/118、训练工程 129/129、Python 53/53 通过。下一步按[复测命令](docs/V4-E4B.md#从归档复测)检查基线。未启动 E5、E6，未跑新的独立路测、公开 352 场或最终留出 240 场。实物未测。

## 2026-12-22 · E4-B4 中期检查

D250、200 Hz，两组前 200 次更新的 576 次配对复测均完整跑完。run/e4b-yLV56Lz3 下执行 `python rl/report_b.py --source "$z" --through 200 --out "$z/report200" > "$z/report200.log" 2>&1`。第 200 次弱锚定在两档通过 42、43 场，首先丢速度分。中锚定两档均过 44/48，球距 RMS 略降，半步长峰值上升。继续评第 300、400 次，不按中期成绩改参数。若两者均无净收益，保留中锚定末次模型作为独立 PPO 参照，弱锚定全程照常报告，不替换冻结学生。

## 2026-12-22 · E4-B4 配对微调开始

D250 冻结学生 1249002，初始价值网络 reference/rl-e4b/A.pt。按 [B4](docs/V4-E4B.md) 在 run/e4b-yLV56Lz3 做五批更新对照，采用小批次 8192。两组均用随机种子 1501000，力矩均方差系数 0.10、0.75。原 E4 两批模型与历史文件逐字节一致，StudentV4、Python 53/53 通过，九个窗口自比力矩差为零。正式训练后核对每百批的闭环和抖动。

## 2026-12-22 · E4-B3 价值预热

按 [B3](docs/V4-E4B.md) 在 run/e4b-yLV56Lz3 采集 bvalue、bcheck，起始种子 1510000、1520000，训练 1200 局、验证 320 局。单输出长折扣失败，双输出 0.99975 / 0.995 的台阶与提前终止 mc_ev 分别为 0.927、0.794，提前终止偏差 +1.58，末 200 ms 仍不可靠。reference/rl-e4b/A.pt 为选定双输出价值网络。换训练池后 8000 局查重、StudentV4 和 Python 53/53 通过。下一步双组试训练。

## 2026-12-22 · E4-B2 探索与动作锚定

按 [B2](docs/V4-E4B.md) 在 run/e4b-yLV56Lz3 运行独立噪声扫描，1500001、1500002 各五档，归档 reference/rl-e4b。轮端 0.04、云台 0.015 过 44、43 场，道路全完赛。500 ms 共模探索约为旧配置两倍。策略锚定改用物理力矩 MSE，保留 PPO 比率及步幅限制，StudentV4 和 Python 53/53 通过。下一步独立生成训练和价值验证局，先测失败预测。

## 2026-12-22 · E4-B1 奖励预检

D250、200 Hz，1249002。run/e4b-yLV56Lz3 中按 E4 文档复核两组逐场表一致。按 [B1](docs/V4-E4B.md) 跑 reward_b.py，旧奖励给负偏置多 0.022 分，新奖励两种偏置均降低总分和折扣回报，四场恢复窗口教师 −0.493、学生 −0.535。保留 reference/rl-e4b 和 run 下未采用版本。CTest 118/118、训练 129/129、接口自测和 Python 53/53 通过。下一步扫描独立高斯噪声和动作锚定。

## 2026-12-22 · E4 已复测，保留冻结的 V4-DAgger

D250、200 Hz，285 维带航向积分保护的 1249002，Critic A。轮端和云台探索标准差为 0.02、0.01。两组共享训练种子 1400007，各更新 100 次。额外 KL 系数 0.02 时，1 ms 和 0.5 ms 开发组均过 44/48，与冻结学生逐场相同。系数 0 时分别过 44/48 和 43/48。追加 1320240～1320335，冻结学生与带约束组两档均过 91/96，另一组过 89/96 和 90/96。所有评估局完赛，首项失分都是速度 MAE 超过 0.10 m/s。无约束组停车误差增大，带约束组球距改善没有保持。没有复现强振荡。不进入 E5 扩训，未用 E6 公开清单和最终留出集。

在 `z=run/e25g-OzomZVwl` 按[实验报告](docs/V4-E4.md)运行 paired 和 repeat。两次的 10 份模型与逐局记录一致。训练碰框 free 7 次、anchor 6 次，按原探索序列复现，片段在 repeat 两个模型子目录。用 `python rl/eval_v4.py --run reference/rl-e4 --out "$z/final-dev" > "$z/final-dev.log" 2>&1` 和 `python rl/pair_v4.py --run reference/rl-e4 --out "$z/final-extra" > "$z/final-extra.log" 2>&1` 复测，[归档](reference/rl-e4/)的 1,632 条道路记录、3,850 个抖动窗口和频谱与首次评估一致。最大原生推理误差 4.77×10⁻⁷。训练工程 CTest 129/129，Python 53/53。E3 的 34 份中间数据已重建、核对 SHA-256 后清理，校验表在 `$z/value-data.sha256`。

下次用[归档复测命令](docs/V4-E4.md#复测)核对两份逐场表。若继续研究 PPO，先查台阶、沟槽碰框前 Critic 的预测误差，以及入障后 0.2～1 秒的跟速。新验证组另抽种子。

## 2026-12-22 · E4 启动配对 PPO

D250，冻结 1249002 和 Critic A，固定轮端 σ=0.02、云台 σ=0.01。[参数与边界](docs/V4-E4.md)。试跑两批，两组首批轨迹逐字节一致，初始步长触发两次回退，8×10⁻⁶ 时接受。导出后原生权重与训练状态一致。StudentV4 和 Python 53/53 通过。在 run/e25g-OzomZVwl 下执行 `CUBLAS_WORKSPACE_CONFIG=:4096:8 python rl/ppo_v4.py --out "$z/paired" > "$z/paired.log" 2>&1`。下一步关探索复测所有检查点，原基线保持冻结。

## 2026-12-22 · E3 探索与 Critic 预热

D250、冻结 1249002、200 Hz。按[复测命令](docs/V4-E3.md)在 run/e25g-OzomZVwl 完成 scan1、scan2、value-data、value 和 value-extra，归档 reference/rl-e3。轮端 σ=0.02、云台 σ=0.01 两次均 44/48。五组同数据预热 32 批，选 A。初验 48 场实际回报解释方差 0.897，追加 192 场 0.593，未达到 0.70 参考值，两次提前终止预测偏高。只推进小规模 E4，保留所有失败和回退基线。训练工程 129/129，接口自测通过。下一步用同一组新训练种子比较有无相对冻结策略的 KL 约束。

## 2026-12-22 · V4-DAgger 冻结

[第三轮](docs/V4-E25G.md)三颗种子保持 17,940 次更新，两档均过 131/144，无退步和提前终止。D250、200 Hz、285 维、标记 2，主模型 `reference/rl-e25g/bounded-1249002.npz` 两档均过 44/48。原始 F1 留在 reference/rl-e25f。实测目录 `z=run/e25g-OzomZVwl`。分步运行 `bash tools/dagger-second.sh --recovery` 的采集与训练、`rl/bc_eval.py` 两档复测和 `python rl/recovery_eval.py --run "$z" --out "$z/g-eval" > "$z/g-eval.log" 2>&1`。归档复测到 verify，逐场结果一致。原生 118/118、Student 6/6、Python 53/53。120 个可重建输入核对哈希后清理，保留失分轨迹。下一步从冻结模型扫描探索噪声，预热 Critic。

## 2026-12-22 · E2.5-G 复核过障恢复

D250，带保护 F1 三颗种子 1249001～1249003。用 `z=run/e25g-OzomZVwl`，`python rl/check_heading.py --out "$z/bounded" > "$z/bounded.log" 2>&1` 核对 294 组一致，权重存入 reference/rl-e25f。重建 build-rl 后执行 `python rl/recovery_gap.py --weights "$z/bounded" --out "$z/gap" > "$z/gap.log" 2>&1`，562 个窗口。两档失分 41 次，在 4.5 秒切换到 200 Hz 教师后有 14 次达标，接管不计分。[报告](docs/V4-E25G.md)和 reference/rl-e25g/recovery.tsv。下一步补一次全新恢复样本，仍按原门槛复测。

## 2026-12-22 · E2.5-F 连续转弯复测结束，后续先用带积分保护的 F1

D250，200 Hz，训练种子 1249001～1249003，左右 S 弯 920110、920111，两档步长。用 `python rl/check_turns.py --out "$z/turns-final" > "$z/turns-final.log" 2>&1`，`z=run/e25f-5emIB8rk`。每次连续执行六轮 16 秒指令。原有限路面上两版各 12 次均在第二段驶出 ±19 m 横向边界，越界早于航向饱和至少 3.45 秒。保留全部失败，从越界前半秒到终止的轨迹在 turns-final。另用无限平面比较，F1 和保护版各 12 次全部完成 96 秒，各段指标一致。最大累计误差 0.1071 rad，未触及 ±1 rad。无限平面结果不计入开发成绩。长时间实体手柄驾驶和有路面支撑时的闭环退饱和未测。

[抗振结论与复现步骤](docs/V4-E25F.md)，[全部连续转弯记录](reference/rl-e25f/turns.tsv)。新增长测后原生 118/118、采样工程 Student 相关测试 6/6、Python 53/53 通过。下次按报告创建新目录后，运行 `python rl/check_heading.py --out "$z/bounded" > "$z/bounded.log" 2>&1` 生成保护版并复核 294 组一致性。重点查入障后的欠速和稳球取舍。仍未冻结 V4，未启动 PPO，默认控制器未变。

## 2026-12-22 · E2.5-F 航向积分保护

F1 新副本把航向累计量限于网络可见的 ±1 rad，权重标记 2。旧标记 1、漏积分和无航向模型均保留。实跑 `python rl/check_heading.py --out "$z/bounded" > "$z/bounded.log" 2>&1`，`z=run/e25f-5emIB8rk`。D250、200 Hz、三颗种子和两档步长，288 组开发路测和 6 组站立，[940,800 拍](reference/rl-e25f/bounded.tsv)输入输出和全部评分一致。合成角速度误差测试覆盖四次换向和复位，反向后一个决策周期退出饱和。下一步连续多次跑 S 弯，不复位，检查累计误差。

重建 build 和 build-rl，`ctest --test-dir build --output-on-failure` 118/118，`ctest --test-dir build-rl --output-on-failure` 128/128，Python 53/53、接口自测通过。三颗带保护模型 C++ 与 PyTorch 输出差异最大 5.37×10⁻⁷。另用 24 场训练和 24 场验证，`python rl/bc.py --bounded --data "$z/small" --out "$z/small-bc" --epochs 2 --hz 200` 跑通导出、监督评估和原生推理。两轮短训只检查接口，数据核对哈希后已清理。

## 2026-12-22 · E2.5-F 复核航向和跟速

同一组 D250、200 Hz、三颗种子和两档步长。对 F0、F1 实跑 `python rl/check_f1.py --out "$z/controls" > "$z/tracking.log" 2>&1`，`z=run/e25f-5emIB8rk`。576 次与归档评分一致，[航向累计量](reference/rl-e25f/tracking.tsv)均低于 1 rad。F1 正常步长 21 次失分全部以欠速为主，5～5.8 秒速度 MAE 为 0.1989 m/s。0.5 ms 的日志缺少每毫秒的第二步，半步长只用原生评分。下一步单独验证持续同向偏差后的航向积分退饱和。

## 2026-12-22 · E2.5-F 两档抗振复测完成

D250、200 Hz、285 维输入。训练种子 1249001～1249003，开发 920100～920147，原地 920099。四组两档共 1,152 次开发路测全部完赛。1 / 0.5 ms 步长的通过数每档满分 144，F0 为 121 / 121，F1 为 123 / 124，F2 为 118 / 117，F3 为 123 / 123。后续先用 F1，只在训练时给历史力矩加噪声。停车球距 RMS 从 9.98 降到 1.32 mm，入障一秒从 21.27 增到 22.52 mm。左右单轮过槽 12/12。F1 未过的 41 次均有速度 MAE 超过 0.10 m/s，一次偏航也超标。未使用公开清单和最终留出集，未启动 PPO。

[结果与复测](docs/V4-E25F.md)，归档 `reference/rl-e25f/`。在 `z=run/e25f-5emIB8rk` 分步执行 `bash tools/dagger-second.sh --vibration` 中的采集、训练与两档 `rl/bc_eval.py` 命令。汇总实跑 `python rl/eval_dagger.py --vibration --run "$z" --out "$z/evaluation" --jobs 24 > "$z/eval.log" 2>&1`。复核到 `$z/recheck`，除耗时外七张表一致。保留 new-normal、new-half 关键轨迹及 evaluation 站立轨迹。120 份输入与上轮哈希一致，清理了 6.53 GiB 可重建数组。Python 53/53 和 StudentSampler 通过，脚本通过语法检查，各段已分步执行。

下一次用 `python rl/bc_eval.py --out "$z/normal" reference/rl-e25f/noise-1249001.npz > "$z/normal.log" 2>&1` 复测（用报告里的新目录和环境）。本次归档复测到 verify，原地通过、40/48、48 场完赛，逐场表与训练输出一致。接着复核累计航向和跟速失分。

## 2026-12-22 · E2.5-F 九个抗振模型已重训复核

D250，285 维输入，200 Hz 出力，训练种子 1249001～1249003。沿用第二轮 C 组的权重配比、初始化和抽样顺序。各模型更新 17,940 次，训练和重训命令分别用 `python rl/dagger_second.py --vibration --run "$z" --out "$z/models" > "$z/train.log" 2>&1` 和同参数输出到 `$z/repeat`。两次所得 45 个检查点和抽样记录逐字节相同。第 60 轮权重与抽样哈希在 `reference/rl-e25f/`。原地站立球距 RMS 从 F0 的 1.43、9.33、18.76 mm 降到三组均低于 1.7 mm。1 ms 正常步长下 F1、F2、F3 分别过 123、118、123 次，144 次均完赛，详见 `run/e25f-5emIB8rk/new-normal/`。下一步按两档步长复核多频响应、停车与不同高度站立。

## 2026-12-22 · E2.5-F 已复现基线，启动抗振对照

D250、200 Hz、第二轮 C 组。按上次交接复测 heading-1249001，37/48、48 场完赛，逐场成绩与归档一致。复采教师、验证及两轮纠错，120 个数组与原始哈希一致。新实验目录 `z=run/e25f-5emIB8rk`。按[抗振对照方案](docs/V4-E25F.md)，F1 加历史力矩噪声，F2 惩罚多频扰动响应，F3 两者合并。三项输入及配比单测通过，实际训练命令为 `python rl/dagger_second.py --vibration --run "$z" --out "$z/models" > "$z/train.log" 2>&1`。下一步对照三颗种子的抽样顺序和闭环结果。尚未变更部署策略或启动 PPO。

## 2026-12-22 · E2.5-E 第二轮评估结束，暂不冻结

D250，200 Hz，三颗种子 1249001～1249003，开发 920100～920147，站立 920099。第一轮降权模型在 1 / 0.5 ms 下通过 122 / 121 次（每档 144 次）。第二轮 A 组合并数据为 118 / 118，B 组恢复小力矩训练权重为 118 / 120，C 组增加航向记忆为 121 / 121。C 组 288 次全部完赛，46 次失分均为速度 MAE 超过 0.10 m/s。正常步长 23 次失分中 22 次以欠速为主。左右单轮过槽最大横移均值从 0.891 m 降到 0.464 m。另断开 C 组航向输入，288 次中有 26 次提前终止。

正常步长下停车末秒球距 RMS 由第一轮 2.79 mm 升至 C 组 9.98 mm。第二、三颗模型在原地每 5 ms 反向出力，差动和横滚出现约 100 Hz 的振荡，三组都有。新站立工况 1290024～1290047 在每档每组均过 72/72，但稳球精度没有改善。下一步先分通道定位振荡，检查历史实发力矩与角速度的反馈，再看入障后跟速。未用公开及最终留出清单，未进入 PPO，默认控制器不变。

[完整报告](docs/V4-E25E.md)与归档 `reference/rl-e25e/`。实测目录 `z=run/e25e-Szg2a3X9`。按 [tools/dagger-second.sh](tools/dagger-second.sh) 分步运行采集、训练及两档 `rl/bc_eval.py`，汇总用 `python rl/eval_dagger.py --second --run "$z" --out "$z/evaluation" --jobs 24 > "$z/eval.log" 2>&1`，诊断用 `python rl/check_second.py --run "$z" --out "$z/controls" > "$z/controls.log" 2>&1`。保留 new-normal、new-half 失败轨迹和 controls/traces 站立轨迹。用 `bash tools/dagger-second.sh --train-only` 在新目录重做采集和训练，120 个数组及 45 个检查点一致。已清理两批共 13.07 GiB 可重建数组，完整脚本的评估段分步验证。原生 118/118、采样 127/127、接口自测和 Python 53/53 通过。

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

[实验报告与实际命令](docs/V4-E25D.md)列出基线复测、分通道接管、训练池与开发集复核。逐局统计在 `reference/rl-e25d/`，现场日志和关键片段在 `run/e25d-PxD8lmzG/`，其中 `final/traces/` 保留站立、过槽及提前终止片段。build 与 build-rl 构建成功，CTest 118/118、127/127，补充历史方向测试后 StudentSampler 复测通过。Python 53/53，reference/smoke.cpp 通过。

下一步按 [V4 方案](docs/V4-Plan.md)做第二轮纠错的配比对照，再单独验证航向记忆。本次只做诊断，未重训、未启用 PPO，也未使用公开清单或最终留出集。在 traybot 环境构建 build-rl 后，下一条复测命令预期得到 834 次运行和 912 个完整窗口。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/e25d-check-XXXXXXXX)
python rl/diagnose_dagger.py --out "$z/final" > "$z/final.log" 2>&1
~~~

## 2026-12-22 · E2.5-C 第一轮 DAgger 已完成，暂不冻结

D250，200 Hz，完整 284 维学生输入。三颗训练种子 1249001～1249003，各自在 1270000～1270191 上独立驾驶，V2.1 recovery 只标注。每个模型都用 17,940 次更新。开发种子 920100～920147，原地 920099。正常步长原版通过 43、33、32 场，等权组 42、39、42，末段降权组 41、40、41。降权组三颗种子两档步长都能站立，等权组第三颗在两档下偏航 MAE 都超出 0.10 rad/s。降权组在左右单轮过槽中仍有两次越界触地，配对停车窗口球距 RMS 从 1.28 升到 2.66 mm。尚未达到稳定替代原控制器的水平。

[结果与命令](docs/V4-E25C.md)对应 `reference/rl-e25c/` 和 `run/e25c-8fiMfOCV/`。本次分步运行 `rl/shadow.py`、`rl/dagger.py`、`rl/train_dagger.py`、`rl/bc_eval.py`、`rl/eval_dagger.py`，按 [tools/dagger-first.sh](tools/dagger-first.sh) 汇总了重做命令。新脚本已做语法检查，未从头再串跑一遍。576 局纠错样本重新采集一致，9 个新模型的 45 个检查点重训逐字节一致。保留 `new-normal/`、`new-half/` 与专家对照的失败轨迹，清理 8.29 GiB 可重建数组。原生 CTest 118/118、采样版 127/127、Python 53/53。未启动第二轮、PPO、公开清单和最终留出验收。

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

[报告和复现](docs/V4-E25.md)记录了 50 条基线、248 个时点、496 次接管，包括另测的出弯和漂移权重。执行 `python rl/handover.py --out "$z/final"`，工作目录 `run/e25-w5fmh6BO/`，保留 `final/traces/` 失败片段，表格和权重在 `reference/rl-e25/`。复跑全部实验，原字段一致。接管功能加入后复测 A 的三个文件逐字节一致。接口自测、原生 CTest 118/118、采样版 127/127、Python 53/53 均通过。

本轮只做诊断。未启动 DAgger 训练、PPO、公开清单或独立留出验收。下一步在 traybot 环境构建 build-rl 后，用 [A 的命令](docs/V4-E25.md#复测-a) 在新目录运行 `python rl/shadow.py --out "$z/alignment"`，核对归档，再按 [E2.5-C](docs/V4-Plan.md) 生成新的训练工况。不得复用此次开发集轨迹训练。

## 2026-12-22 · E2.5-A 影子教师通过对齐和无干预检查

D250，V2.1 recovery 与 E2 原版 bc200，训练种子 1249001。六局教师原轨迹重放中，19,200 拍的限幅标签与 E2 完全一致。学生在开发种子 920100～920147 和原地站立 920099 两档步长下共 98 局，挂载前后 2,343,114 个物理步的轨迹一致，成绩仍为 43/48 和 42/48。

[复测命令和记录](docs/V4-E25.md)对应 `reference/rl-e25/` 和 `run/e25-w5fmh6BO/alignment/`。执行 `python rl/shadow.py --out "$z/alignment"`。接口自测、原生 CTest 118/118、采样版 127/127、Python 53/53 均通过。尚未用这些标签训练。下一步单独做接管诊断，检查教师在学生偏离后能否恢复。

## 2026-12-22 · E2.2 航向记忆未改善过槽，保留 E2 原版

D250，200 Hz，60 轮，含恢复段。训练种子 1249001～1249003，开发种子 920100～920147。只增加时间常数 2 秒、限幅 ±0.25 rad 的偏航误差漏积分。原评分不变，1 ms 步长从 108/144 降至 106/144，0.5 ms 从 106/144 降至 104/144。左右单轮过槽两档共 12 次均提前终止，第二颗种子还在左右 S 弯出弯时倾角越界。冻结网络后切断新增通道，过槽仍无完赛。

[实验与复测命令](docs/V4-E22.md)对应 `reference/rl-e22/`。工作目录 `run/e21-Fr8thCk6/` 中，训练用 `rl/bc.py --hz 200 --recovery --heading --every 999`，失败片段在 `yaw/`、`yawhalf/`，路径在 `paths/`。36 个示范数组再次核验后已清理。原版权重两档步长 96 场复测完全一致。接口自测通过，原生 CTest 118/118、采样版 127/127、Python 53/53。DAgger、PPO、公开 352 场和新留出集尚未启动，先保留开发集与最终验收的隔离。

下一步按 [E2.5](docs/V4-Plan.md)验证影子教师不干预驾驶，再采纠错示范。先在 `TrayBot-C/` 激活 traybot 并构建 build-rl，执行以下命令复核 43/48。

~~~bash
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/e25-XXXXXXXX)
python rl/bc_eval.py --out "$z/check" reference/rl-e2/bc200.npz > "$z/check.log" 2>&1
~~~

## 2026-12-22 · E2.1 保留完整实发力矩输入

D250，200 Hz 纯 BC，60 轮。训练种子 1249001～1249003，开发种子 920100～920147。完整输入三次通过 43、33、32 场。只留轮矩平均值通过 27、29、23 场，原地末秒车速均值从 0.0118 降至 0.0048 m/s，碰框却从 3 次增至 30 次。250 Hz 去掉力矩可减轻长训练后的漂移，整体成绩仍低于 200 Hz。站立和道路评分沿用 E2。

[实验与复测命令](docs/V4-E21.md)覆盖 48 个模型和 2304 场，归档在 `reference/rl-e21/`。工作目录 `run/e21-Fr8thCk6/`，失败片段在 `failures/`。原版 576 场复测、bc200 重训和示范数组校验一致。原生 CTest 118/118、采样版 126/126、Python 53/53。未开始 DAgger、PPO 或最终验收。下一步沿用下方 E2 的半步长命令核对左轮过槽，再单测航向记忆。

## 2026-12-22 · E2 完成，冻结 200 Hz 纯行为克隆基线

[实验报告和复测说明](docs/V4-E2.md)记录了全部 19 个候选。在 D250、轮端各 8 N·m、云台各 4 N·m 上，学生每 5 ms 独立输出四路力矩。入选 `reference/rl-e2/bc200.npz` 用种子 1249001 和 611,768 个可靠标签训练 60 轮，含恢复段，四轴等权。250 Hz 对照权重为 `bc250.npz`。最后补测的三组云台损失加倍分别过 41、39、28 场，平均通过数与等权相同，提前终止合计多 1 场。

开发种子 920100～920147。正常步长 1 ms 学生 43/48、同频教师 44/48、原生教师 45/48。学生全程完赛，平均球距 RMS 5.213 mm，五场速度 MAE >0.10 m/s。0.5 ms 积分时学生 42/48，`local/07` 左轮过槽后最大横移 1.395 m，11.144 秒左轮中心越界，11.557 秒触地。不同训练种子成绩波动，不能据此宣称泛化通过。未运行 DAgger、PPO、公开 352 场或最终留出测试。

两份归档权重在两档步长的 192 场复测评分一致，30 个学生抖动窗口可复现。36 个示范数组重新生成并按字节核对，200 Hz 权重复训一致。原生 CTest 118/118、采样版 126/126、Python 53/53。记录在 `run/e2-NHjm4C32/`，失败轨迹在 `final-normal/` 和 `final-half/`。已清理可复现的逐拍示范数组，重建命令见报告。

下次在 `TrayBot-C/` 激活 `traybot`，构建 `build-rl` 后执行下列命令。下一步按 [E2.5 方案](docs/V4-Plan.md)验证影子教师不干预驾驶，再做纠错示范，优先检查过障后的航向与横移。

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

D250、两层 128 单元，CUDA 上使用 Smooth L1（β=0.05）、Adam、批次 2048。训练 60 轮的 200 Hz 短历史组通过 9/48，加 EMA 后 35/48，再加入正常恢复段后 43/48。250 Hz 分别为 28、38 和 16 场。加入恢复段后换三个网络种子 1249001～1249003，200 Hz 分别过 43、33、32 场，250 Hz 过 16、35、34 场。首轮差距未稳定重现。把 250 Hz 延长到 100 轮、200 Hz 延长到 125 轮，累计样本数接近，两组成绩反而下降。全部 16 个模型的[结果](reference/rl-e2/summary.tsv)、曲线和逐场表均保留。

保留 200 Hz 的 `rec200` 为纯 BC 基线，另存 250 Hz 的 `base250` 作对照。原始命令为 `python rl/bc.py --data "$z/demos" --out "$z/rec200" --hz 200 --recovery`，`z=run/e2-NHjm4C32`。下一步从归档权重复测、保留关键失分轨迹，按相同窗口复核抖动和积分步长。尚未运行 DAgger 或 PPO。

## 2026-12-22 · E2 教师示范

在 `run/e2-NHjm4C32/` 复核 E1，接口测试和 30 个抖动窗口一致，200/250 Hz 每批中位数 1.561/1.568 秒。首次示范回放物理状态一致但学生输入有 4.97% 的元素不同。查到学生未开启自适应姿态和速度估计，已统一两条学生路径的估计器，独立驾驶仍不构造教师。重新跑原速、250 和 200 Hz，6 场共 91,200 次决策的输入、标签、实发和后继状态全部对齐。原生 CTest 118/118、采样版 126/126、Python 53/53。

在 `traybot` 环境用上一节相同的环境变量，在新目录依次运行 `python rl/bc_data.py --pilot --out "$z/pilot2"` 和 `python rl/bc_data.py --out "$z/demos"`。训练 192 场、独立验证 24 场，均为 D250，按整局分开。V2.1 限幅后保持在两档的训练集分别过 178 和 177 场，验证集均过 23 场。清单与核对结果见 [rl-e2](reference/rl-e2/)。下一步训练纯 BC，关闭教师做独立驾驶评估。

## 2026-12-22 · E1 完成，E2 优先试 250 Hz

[独立推理与计时报告](docs/V4-E1.md)和[逐批数据](reference/rl-e1/)已归档。D250 的 24 条计时轨迹（940100～940123）每批推进 384 仿真秒。8 轮交替测量，200 Hz 用 1.529 秒，250 Hz 用 1.552 秒，中位数差 1.49%，低于 15% 参考线。250 Hz 单次推理 P99 为 6.01 µs，含全部历史更新的周期累计 P99 为 8.92 µs。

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

下一步按 [E2 方案](docs/V4-Plan.md)抽新训练种子，先验证观测与限幅后、滞后前的教师标签对齐，再小规模对照 250 和 200 Hz。计时组、开发组、公开和留出清单均不参与训练。

## 2026-12-22 · E1 独立学生接口

学生使用 284 维输入、两层各 128 单元，直接输出四路力矩。历史覆盖 20 ms，另可启用 50/300 ms EMA。推理路径没有教师、地形真值和 Critic 输入。运行 `ctest --test-dir build-rl -R Student --output-on-failure` 可复核时钟、光幕缺测、镜像、保持、复位、步长减半、回放和分配。测试最初遗漏模拟时钟，分配测试还错误地加载了粗糙路，改用 1 ms 时钟和完整的平地转弯记录后通过。200、250、500 Hz 每档预热后连续回放 16,000 拍，推理零堆分配。原生 CTest 118/118、采样版 126/126、工具测试 53/53。

用种子 940000 的随机网络在 D250 两个工况（940001、940002）检查三档频率和两种记忆配置。2,124 个决策的 C++ 与 PyTorch 归一化动作最大绝对差为 1.20e-7 以内，门槛 2e-5。随机学生在 0.505～0.658 s 倾角越界，不能按提前退出的整局时间比较吞吐。记录在 `run/e1-13HhtUHh/agreement.json`。下一步用固定时长实测成本，另存教师抖动基线。

## 2026-12-22 · E1 光幕分轴校正

从 `bc31d86` 复跑下方 E0 命令，逐场表、半步长、站立和轨迹摘要与存档一致。观测接口升至第 2 版，增加 X、Y 最近一次有效校正的采样时刻、到达时刻和当时位置，旧字段保留。单轴失效、过期、重复、乱序、恢复和复位测试通过。重新构建两套程序后，原生 CTest 118/118、采样器相关测试 6/6、接口自测通过。运行 `PYTHONPATH=build-rl:rl python -c 'import e0,sys; e0.verify(e0.load_plan(),24,e0.Path(sys.argv[1]))' run/e1-13HhtUHh/axis`（先建空目录），D250 的 48 场、768,000 拍仍与 E0 摘要完全一致。记录在 `run/e1-13HhtUHh/`。下一步验证学生独立推理。

## 2026-12-22 · V4 E0 力矩保持

**E0 已完成。E1 首选 200 Hz 四路直接力矩，短测 250 Hz，保留 500 Hz 对照。** [选频依据和复测方法](docs/V4-E0.md)已归档。默认驾驶配置未变。

D250、轮端各 8 N·m、云台各 4 N·m，`mpc21 + recovery`，开发种子 920100～920147，站立另用 920099。500 Hz 原始请求保持和原生 V2.1 共 768,000 个电机拍逐拍一致，独立命令行评分也相符。积分步长 1 ms、从 0 ms 开始时，原生通过 45/48，限幅后保持 500、250、200、100 Hz 依次通过 45、42、44、43 场。全部完赛，平地均为 12/12。200 Hz 混合路平均球距 RMS 为 4.596 mm，原生为 4.675 mm。新增失分 `mixed/11` 的速度 MAE 为 0.1022 m/s，门槛为 0.10 m/s。

换起始时刻，250 Hz 通过 42～45 场，200 Hz 通过 42～44 场。步长减半后原生也在 `mixed/11` 超线，200 Hz 比同期原生多丢 `disturb/02`。不能凭一场之差锁定训练频率。E0 仅计教师采样耗时，学生接口、GPU 更新、示范和 PPO 尚未开始。

源码基于 `5aa259d` 加本次工作区改动。清单、轨迹摘要、逐场成绩和独立计时在 [reference/rl-e0/](reference/rl-e0/)，本机日志和失败片段在 `run/e0-ilWzRvWT/`。完整重跑与首轮的清单、轨迹摘要、逐场表、半步长表、站立结果按字节一致。原生 CTest 117/117、带采样模块 CTest 121/121、Python 工具测试 53/53 和 `reference/smoke.cpp` 均通过。

下次先在 `TrayBot-C/` 激活 `traybot`、按 [E0 说明](docs/V4-E0.md#复测)构建，再用以下命令复现。核对后从 [E1](docs/V4-Plan.md) 的光幕分轴时间戳、可用观测和独立推理开始。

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

已整理 [V4 实验方案](docs/V4-Plan.md)。接续顺序有一处调整，先做 E0 力矩保持对照，再采集示范。200 Hz 决策与 500 Hz 内环的采样时刻会交替错开，限幅后保持也可能改变高速轮端可用力矩，因此先分开验证这两个影响。此次只整理文档，E0～E6 均未执行，没有新训练结果或选定的频率。

下次在 `TrayBot-C/` 运行 `python3 tools/course_compare.py reference/course-v1/mpc21.tsv reference/rl-v3d/gate.tsv`，核对挑战组 134 对 137。然后固定开发清单，以 D250、单轮 8 N·m、`mpc21 + recovery` 为基线，验证 500 Hz 保持原始请求逐拍等价，再比较四档频率和两种保持方式。

## 2026-12-21 收工交接

训练性能优化已通过验收。V2.1 仍是驾驶和新算法的对照。保留原始 B-0250 和 V3-D 门控两种结果。公开挑战组门控比 V2.1 多过 3 场，减半步长后只有 1 场仍保留优势。另抽 120 场，两者各过 101 场。端到端示范采集、行为克隆和 PPO 微调均未启动。

[示范采集](Roadmap.md#imitation)安排在 E0 和 E1 之后。用新的训练种子做一小批示范，先验证观测和四路动作的时间对齐，再扩充数据。公开 352 场和已经看过结果的 120 场保留作回归对照。

## 端到端 PPO 前的性能优化 · 2026-12-21

[训练速度复测](docs/TrainingSpeed.md)完成，沿用 V3-C2 做性能对照，未启动端到端训练。训练采样可复用 MuJoCo 的前向计算，CUDA 用图重放固定大小批次的前向、反向和梯度裁剪。原生评分和驾驶不变。WSL 中 i7-13700F、RTX 5080，24 线程，种子 20261227，难度 0.4，24 局一批，每组 8 次更新。去掉首批后 100 Hz 从每秒 8,386 提至 16,127 个决策步，200 Hz 从 12,286 提至 27,231。200 Hz 整卡平均占用 23.5%，采样占总耗时 69%。这些数据只用于估算训练速度。

本轮 `z=run/throughput-MpTj9eEZ`。两套构建都执行 `cmake --build` 并行编译。用 `python rl/benchmark_c.py --out "$z/benchmark" --monitor-gpu` 复测同一频率下两条路径的逐批一致性，见 [summary.json](reference/rl-speed/summary.json) 和 [updates.tsv](reference/rl-speed/updates.tsv)。另用修改前的文件留样核对首轮加速结果，见 `fast-compare.log`。用 `bash "$z/resume.sh"` 拆分 100 Hz 训练。最初的核对脚本误用张量比较器比较随机数生成器名称，改用字典相等比较后执行 `python "$z/resume_check.py" "$z"`，3+5 次和连续 8 次的状态相同，见 `resume_check.log`。

用 `python "$z/check_public.py"` 和 `rl/benchmark_c.py` 的 `verify_course(24)` 分别核对普通路径和训练加速路径。V2.1 与 B-0250 各 352 场，共 1,113,077 个有效决策步。全部采样数据、评分和终止原因完全一致。见 `public.log`、`course-verify.log` 和 [数据摘要](reference/rl-speed/course.json)。`reference/smoke.cpp` 通过，`ctest --test-dir build --parallel 3 --output-on-failure` 通过 117/117，同样运行 `build-rl` 通过 120/120。`python rl/test_c.py -v` 通过 16/16，`PYTHONPATH=tools python -m unittest discover -v -s tests -p '*.py'` 通过 53/53。见 `interface.log`、`ctest.log`、`ctest-rl.log`、`test-c.log`、`python.log`。

需要重新测训练速度时，按[复测说明](docs/TrainingSpeed.md#复测)设置环境，执行 `python rl/benchmark_c.py --monitor-gpu --verify-course --out "$(mktemp -d run/perf-XXXXXXXX)/benchmark"`。端到端控制接入后需重新实测，再估算训练量。未做 GPU 物理后端迁移。

## V3-D · 2026-12-21

[免训练门控对照](docs/V3-D.md)已完成。保留 V2.1，未启动新策略训练或端到端控制。B-0250 权重、D250 8/4 N·m、recovery、100 Hz 残差、控制周期和评分均不变。常规、挑战、边界三组中，V2.1 通过 154/156、134/156、26/40，门控通过 154、137、26 场。原残差通过 153、119、22 场，固定乘 0.34 通过 154、132、25 场。四组完整记录可按[复测命令](docs/V3-D.md#复测)核对。

本轮 `z=run/v3d-Dsu6D8Az`。预检 `python tools/course_compare.py reference/course-v1/mpc21.tsv reference/course-v1/B-0250.tsv` 与上轮逐项相同。用 `python rl/probe_d.py --split dev --out "$z/dev"` 检查 83101 的 48 场，按实发轮矩修正 RMS 匹配固定系数。再按报告运行 `tools/course.py` 四组，每组 24 线程，`--bridge` 和未门控 B-0250 的 352 场逐字节复现原表。`python rl/probe_d.py --split test --scale .34 --out "$z/test"` 使用 93101 的 120 场，难度均为 0.4。门控与 V2.1 各通过 101 场，救回 9 号台阶，丢掉 98 号右轮沟槽。门控球距峰值 125.43 mm，门槛 100 mm。原残差和固定比例分别过 94、98 场。见 [test.tsv](reference/rl-v3d/test.tsv) 和本地 `suite.log`。

`python rl/recheck_d.py --run "$z"` 把 5 场通过状态改变的工况和 16 条标准混合路从 1 ms 改为 0.5 ms 复核。挑战组左轮凸台仍有收益，左右凹坑速度 MAE 为 0.10219、0.10119 m/s，均超 0.10 m/s。98 号仍超球距峰值。混合路两组均全过，1 ms 球距 RMS 从 4.552 到 4.825 mm，0.5 ms 从 4.725 到 4.731 mm。见 [half.tsv](reference/rl-v3d/half.tsv)。本轮没有重跑旧清单或实车验证。

`reference/smoke.cpp` 编译运行通过，两套构建完成，`ctest --test-dir build --parallel 3 --output-on-failure` 通过 117/117，同样运行 `build-rl` 通过 120/120，含 `rl/test_c.py` 13 项。`PYTHONPATH=tools python -m unittest discover -v -s tests -p '*.py'` 通过 53/53。日志见 `interface.log`、`ctest.log`、`ctest-rl.log`、`unit-c.log`、`unittest.log`。下次先执行 `python tools/course_compare.py reference/course-v1/mpc21.tsv reference/rl-v3d/gate.tsv`，复核挑战组的 3 场新增通过和 0 场退步。

## D250 同场测试集 d250-1 · 2026-12-21

按[分组方案](docs/Course.md)建立 352 场公开对照。常规与挑战各 13 项，每项 12 场，边界另列 40 场。各方案都用 D250、8/4 N·m、recovery、1 ms 步长，完整 16 秒任务。输入和种子见[清单](reference/course-v1/plan.jsonl)，摘要见 [runs.json](reference/course-v1/runs.json)。沿用原生门槛，未改控制器，也没有删改旧 2,619 场记录。留出验证、重新训练和实车测试不在本轮范围。

本轮目录 `z=run/course-v1-gc8C6xR0`。先用 `python tools/course.py --list` 固定清单，摘要以 `1dd11bf36057505e` 开头。用 `python tools/course.py --controller mpc21 --jobs 16 --tmp /dev/shm --out "$z/mpc21"` 跑 V2.1，替换为 `mpc` 重跑 V2，`classical` 的并发数为 12。逐场核对三个原生方案的模型摘要一致。常规都过 154/156，挑战按 V1、V2、V2.1 顺序为 132、128、134，边界为 28、27、26。

首次跑 `--bridge` 时，6 场急停的评分数值与命令行不同。训练接口已有急停参考，却没把急停约束传给 MPC。补齐新接口的配置并覆盖急停和 S 弯测试。重新执行 `cmake --build build-rl --parallel` 后，设置 `PYTHONPATH="$PWD/build-rl"`，用 `python tools/course.py --bridge --jobs 20 --out "$z/bridge2"` 重跑，`cmp "$z/mpc21/cases.tsv" "$z/bridge2/cases.tsv"` 一致。修正前的 `bridge/` 和 `ppo/` 不用于对照。

用 `python tools/course.py --actor reference/rl-v3c2/B-0250.npz --jobs 16 --out "$z/ppo2"` 复测，依次通过 153、119、22 场。使用 `python tools/course_compare.py "$z/mpc21" "$z/ppo2"` 比较，结果与两份留档表的比较逐字节一致。常规两场共同失分是正负 2 N·s 纵向冲量造成的速度误差。单独复测 `regular/push/09`，原生 `replay --verify` 16,000 帧无差异，见 `repeat/` 与 `replay.log`。

工具测试 52/52，`ctest --test-dir build --parallel 3 --output-on-failure` 117/117，换为 `build-rl` 120/120。日志为 `course-tests.log`、`build-test.log`、`build-rl-test.log`。下次从 `python3 tools/course_compare.py reference/course-v1/mpc21.tsv reference/course-v1/B-0250.tsv` 核对分组结果，再按报告重跑目标工况。

## V3-C2 · 2026-12-21

**完成两组各 500 次更新，继续使用 V2.1。** 两组共 24,000 局，种子 20261223，100 Hz，难度 0.9。开发集 81021 和 81022 合计 144 场，要求至少 93 场通过、提前终止少于 17 场，标准路 16/16 且球距 RMS 不超过 4.55 mm。[20 份权重](reference/rl-v3c2/screen.tsv)最高通过 88 场，原先提前终止的 17 场没有一场转为通过。没有启动 C4 多种子、C5 新留出、C6 原清单 2,619 场或端到端训练。

按[对照方案](docs/V3-C2.md)继续，目录 `z=run/v3c2-35Da1rhF`。复测上轮 81022 的 14 号沟槽，四组指标与留档逐字节相同，见 `preflight.log`。上轮四路力矩训练日志实际为 1,568 个梯度步，48 次更新中策略均值 RMS 有 19 次下降。原始代码和结果可从 `c441594` 复核。

- `python rl/check_c2.py` 核算速度、球距和动作代价，分别为 +2.097、+1.233、−0.085。见 `scales.log`。运行 `python rl/test_c.py -v`，9 项通过，包括禁用通道采样值改变时更新结果完全相同。见 `pretests.log`。`bash "$z/run-tests.sh"` 工具 46/46，相关 CTest 4/4。
- `bash "$z/pair.sh"` 运行 A 组 `--gimbal 0` 和 B 组 `--trim`，各 250 次更新、每批 24 局、24 线程。用 `python "$z/assess.py" A B` 在每 50 次的权重保存后独立复测。基准 88/144、提前终止 17 场，标准路 16/16、4.5517 mm。新奖励下固定短局平均回报 30.90，见 `screen/base.json`。
- A 组第 50～250 次依次通过 88、87、88、86、78 场。第 250 次丢掉 10 场，7 场速度失分、2 场没有压中目标、1 场球距超标。标准路 14/16，另两场速度误差超过 0.1 m/s。最后 50 次均值 RMS 0.151，训练解释方差 0.917。另用 `python "$z/critic.py" A` 比较固定短局真实折扣回报，解释方差 0.403。见 `summary-A.log`、`A-value.json`、`screen/A-0250.json`。
- 运行 `bash "$z/resume-check.sh"`，两次连续 GPU 更新与中途保存后续训的训练状态、指标和输入完全相同。A 组动作幅度仍在增长，按对照方案续至上限 500 次。用 `bash "$z/continue.sh" A` 从第 250 次的训练状态继续，写到新目录 `A2/`，用 `python "$z/continue-screen.py" A2` 每 50 次复测。
- B 组前 250 次依次通过 86、86、88、87、84 场。第 250 次提前终止 18 场，标准路通过 16/16，球距 RMS 5.16 mm。用 `bash "$z/continue.sh" B` 和 `python "$z/continue-screen.py" B2` 做同样的续训和配对。
- B 组后 250 次依次通过 78、76、75、70、71 场。第 500 次提前终止 18 场，标准路通过 10/16，球距 RMS 5.57 mm。用 `python "$z/acceleration.py" B2-0500` 和 `python "$z/prefix.py" B2-0500` 复测起步影响。前 3.5 秒关闭残差后开发集 87/144，标准路 16/16，球距 RMS 5.13 mm。
- A 组后 250 次依次通过 73、75、74、72、69 场。末次相对基线丢掉 19 场，18 场速度失分，1 场球距失分。用 `python "$z/arrival.py" A2-0500` 复算速度窗口。17 场非平地速度失败中，入障前的误差占新增误差的 43%。再运行 `python "$z/power.py"`、`python "$z/acceleration.py" A2-0500` 和 `python "$z/prefix.py" A2-0500`。起步前 3.5 秒关闭残差，标准路从 7 场恢复到 16 场，开发集恢复原来的 88 场。标准路球距仍有 5.10 mm。详见[分段回放](docs/V3-C2.md#欠速从什么时候开始)，没有在策略里加固定时间开关。
- `python rl/check_c2.py --critic "$z/A" "$z/B" "$z/A2" "$z/B2"` 可复核[固定 48 局](reference/rl-v3c2/value.tsv)。末段训练解释方差均约 0.935，固定短局实际折扣回报的解释方差仅为 0.544、0.483。用 `python "$z/all-results.py" A A2 B B2` 和 `python "$z/verify.py"` 核对 12,000 对输入相同，权重摘要与评测记录一致。见 `stats.log`、`verify.log`、[训练统计](reference/rl-v3c2/training.tsv)。
- `PYTHONPATH=tools python -m unittest discover -v -s tests -p '*.py'` 通过 46/46，`python rl/test_c.py -v` 通过 10/10，`ctest --test-dir build-rl --parallel 3 --output-on-failure` 通过 120/120。见 `tests-final.log`、`checks-final.log` 和 `ctest-tags.log`。另测仅启用云台时 TensorBoard 保留通道号 2、3。用 `rl/screen_c.py --extra-dev` 从留档的 A 组第 250 次权重复跑，开发和标准路表与首次输出逐字节相同，见 `recheck.log`。按报告单独复现沟槽和凹坑，见 `groove/`、`pit/`。

下次从[复测环境](docs/V3-C2.md#离线核对)开始，运行 `python rl/screen_c.py --jobs 24 --extra-dev --actor reference/rl-v3c2/A-0250.npz --out "$(mktemp -d run/check-XXXXXXXX)/screen"`，预期开发集 78/144、标准路 14/16。完整训练命令见[复测](docs/V3-C2.md#复测)。继续工作时，先检查普通加减速时的干预和过障后的球距，再决定是否更换策略结构。

## V3-C · 2026-12-21

**C3 小规模对照已完成，继续保留 V2.1。** 三组共 3,456 局，复用同一组 1,152 个工况。轮端单独训练曾多过一场，另外 96 场开发工况没有重复出通过率收益。标准路线能把球距 RMS 降到 4.40 mm 的组合又多了一场碰框。因此未启动 C4 万局训练、200 Hz 性能对照、C5 独立验证或 C6 原清单 2,619 场复测。详见[小规模训练结果与复测](docs/V3-C-results.md)。

开工前已写入 [V3-C 方案](docs/V3-C.md)。本轮目录 `z=run/v3c-5ezAdGvU`，D250、8/4 N·m、`mpc21 + recovery`。继续保留 V2.1。

- 按上轮交接命令复跑 910732 的第 237 场，输出到 `$z/preflight`，六组指标与上次逐字节相同。原生通过，第二轮四路修正同时打开后速度 MAE 0.1520 m/s，超过 0.1 m/s。
- C0。用 `cmake --build build-rl --target traybot_rl traybot --parallel` 构建，激活 traybot 并设置 `export PYTHONPATH="$PWD/build-rl:$PWD/rl"`。运行 `python "$z/precheck.py"`。237 号台阶用 1 ms 步长，16°、20 mm 混合路用 0.5 ms 步长和 2 ms 云台滞后，共 48,000 步。零残差与原生的请求、限幅、实发、位置、速度逐步一致，原有评分指标一致。见 `precheck.log`。
- C1。运行 `python "$z/c1.py"`。在 910732 的第 117 场对两个轮端输出层给相同的 ±0.3 偏置。反向时，基础请求超出可用力矩 0.8 N·m 以上的 591 个单轮采样点实际减矩最多 0.5781 N·m，其中 200 点处于降额区。同向时 796 点均未突破限幅。两次均因倾角越界结束，固定偏置只验证执行器。见 `c1.log` 和 `c1-*.npz`。
- C2。运行 `python rl/train_c.py --out "$z/torque"`。种子 20261223，难度 0.9，100 Hz，6 帧，轮端和云台上限分别为 2 和 0.5 N·m，12 线程采样，RTX 5080 更新。48 × 24 局，768,713 次决策，仿真 7,686.573 s，采样 97.42 s，含更新共 112.38 s。原生与训练端输出均值最大绝对差 8.94e−8，门槛 2e−5。每 16 次更新分组，平均回报 36.59、37.02、38.03，提前终止 46、43、38 场。见 `torque/updates.jsonl`。这三组工况不同，不能直接作为扩大训练的依据。
- C3。运行 `python rl/screen_c.py --actor "$z/torque/actor-"{0016,0032,0048}.npz --out "$z/torque-dev"`。关闭探索后，固定短局 77533 的回报 41.11、39.54、41.05，提前终止 3、4、3 场，基准为 39.55、4 场。开发集 81021 三次均为 26/48，未超过基准。1 号台阶从超标完赛变为碰框，提前终止从 7 增到 8。标准路线都过 16/16，平均球距 RMS 为 4.62、4.73、4.71 mm，均高于基准 4.55 mm。未满足扩大训练条件，转做通道拆分和云台角度修正对照。见 `torque-dev/`。
- 线程对照。用 `python "$z/workers.py"` 固定 24 个工况、策略和噪声，8、12、16、20、24 个工作线程各跑 3 次，全部样本和指标一致。各组采样中位耗时 2.51、2.16、1.90、1.69、1.42 s。24 线程吞吐为 118.2 倍实时，较 12 线程提高 52%。本机后续用 24 线程，见 `workers.json`。
- 运行 `python rl/diagnose_c.py --actor "$z/torque/actor-0016.npz" --split dev --seed 81021 --index 1 --out "$z/step1"`。只留轮端仍碰框。只留云台时峰值从 177.09 降至 155.13 mm，但速度和球距仍超标。见 `step1/`。
- 云台目标角对照。用 `python rl/train_c.py --trim --jobs 24 --out "$z/trim"` 复用相同的 1,152 个工况与随机数种子。上限 ±0.02 rad，下一内环节拍起生效。训练 73.52 s，其中采样 64.31 s。用上面的筛选命令改为 `trim` 和 `trim-dev`。三个检查点均通过 26/48，提前终止 8、7、7 场，标准路 16/16，球距 RMS 4.67、4.84、4.92 mm。固定短局回报 41.13、39.55、41.10。角度修正在后两次消除了新增碰框，但没有提高通过数。
- 拆分通道。用 `python rl/screen_c.py --jobs 24 --ablate --actor "$z/torque/actor-0016.npz" "$z/trim/actor-0016.npz" --out "$z/ablation"`。四路力矩版只留轮端时 26/48、提前终止 8 场，混合路 RMS 4.403 mm。只留云台时 26/48、提前终止 7 场，RMS 5.070 mm。筛选工具的平路稳态统计已排除带外力冲量的工况，复测以 `ablation/` 和 `screen/` 为准。
- 只训练轮端。运行 `python rl/train_c.py --gimbal 0 --jobs 24 --out "$z/wheels"`，耗时 75.27 s。筛选见 `wheels-dev/`。第 16、32、48 次更新通过 27、26、26 场，提前结束 7、7、8 场，标准混合路 RMS 4.65、4.70、4.68 mm。第 16 次更新在开发集 31 号把速度 MAE 从 0.1098 降到 0.0857 m/s，固定短局回报 39.53，仍低于基准 39.55。两种只输出轮矩的方案把每轮修正上限减至 1 N·m 后均提前终止 8 场，见 `half-dev/`。
- 扩展开发集。用 `python rl/evaluate.py --jobs 24 --split dev --seed 81022 --count 96 --actor "$z/torque-wheelsonly.npz" "$z/wheels-wheelsonly.npz" --out "$z/extra-dev"`。逐场通过状态与基准相同，均为 62/96。14 号从碰框变为跑完但超标，8 号从碰框变为倾角越界。用 `python "$z/replay-cases.py"` 核对 81021 的 1、31 号和 81022 的 8、14 号，逐场指标相同，轨迹在 `replay-*.npz`。未使用新独立测试种子。
- 运行 `bash "$z/final-check/check.sh"`，原生 117/117，训练构建 120/120，工具 46/46，参考接口自测通过。原生策略推理与零残差执行器路径的 16,000 步分配检查为零。三份[代表权重和数据](reference/rl-v3c/)已核对哈希。执行文档中的复测命令，三份开发集、三份标准路和两份扩展开发集对照表全部逐字节一致。见 `candidates.sha256`、`example-0.log`、`example-1.log`。复跑 `python rl/benchmark.py --actor reference/rl-v3c/torque-0016.npz`，24 线程仍最快，见 `bench-final.log`。

补查 14 号沟槽的四组轨迹见 `groove-14/`。复查可在训练环境执行 `PYTHONPATH=build-rl python rl/diagnose_c.py --actor reference/rl-v3c/wheels-0016.npz --split dev --seed 81022 --index 14 --out run/v3c-groove-14`。若继续优化，先在新训练工况比较恢复段的车速误差与球距，保留 81021 和 81022 作为开发对照。

## V3 第二轮 · 直行偏置与左右对称 · 2026-12-21

**保留 V2.1。** 新策略修复了旧测试第 34 场的直行偏置，但在新测试中净少过 4 场，还多了 5 次碰框。详见[轨迹图和逐场对照](docs/ResidualSymmetry.md)。没有新增限速，也没有改验收门槛。未把候选接入实驾或复跑原清单 2,619 场，因为独立测试和标准路稳球表现都未超过原生对照。

本轮目录 `z=run/v3b-ri1dmVb1`。D250、每轮 8 N·m、云台每轴 4 N·m，基准仍为 `mpc21 + recovery`。用上轮命令复跑 16 条混合路，配对表与 `reference/rl-v3/routes.tsv` 逐字节一致。

- 上轮第 34 号工况只用于诊断，独立验证须换种子。用 `python "$z/probe.py"` 和 `python "$z/differential.py"` 记录 1 ms 轨迹。旧网络在 4.5～5.65 s 内给左、右轮的平均修正分别为 −0.02467、−0.00057 N·m。到 5.8 s 两轮前后相差 2.36 mm，过槽后恢复承载相差 7 ms。6.14～6.35 s 内只有一个轮子承载的时间由 0 增到 153 ms，支点横向速度峰值从 0.032 升至 0.613 m/s。承载用接触法向力大于 1 N 统计，控制器不读取该数据。见 `diff.log` 和 `base.npz`、`old.npz`。
- 单留轮端差动修正仍碰框，单留共模修正球距峰值 89.84 mm。旧权重直接加镜像对称约束，直行时两轮修正相同，该局峰值 102.81 mm，仍超过 100 mm。开发集 26/48，标准混合路球距 RMS 4.85 mm。见 `projection.log`。
- 训练种子 20261221。用 `python rl/train.py --updates 24 --paired --feedback --out "$z/feedback"` 训练 288 局，858,366 次决策、4,291.773 s 仿真。PyTorch 和原生均值最大绝对差 2.39e−7，门槛 2e−5。另两组分别改用 `--mirror` 和 `--speed-gain .7 --rate-weighted`，输出到 `mirror/`、`rate/`。同一批开发集 81021 和 16 条混合路比较第 8、16、24 次更新，见 `compare.py` 和各组 `*-dev.json`、`*-routes.json`。
- 固定 `w=reference/rl-v3b/feedback-0024.npz`，见 `frozen.sha256`。用 `python rl/diagnose.py --actor "$w" --split test --seed 910731 --index 34 --out "$z/new34"` 复查，球距峰值 87.92 mm，通过。按同一命令改用首轮权重，见 `trace34/`。标准路线两版都通过 16/16，球距 RMS 由 4.55 升至 4.78 mm，见 `routes/`。
- 改用新种子，执行 `python rl/evaluate.py --actor "$w" --split test --seed 910732 --count 480 --jobs 16 --out "$z/test"` 和 `python "$z/previous.py"`。V2.1、首轮、第二轮各通过 299、297、295 场。第二轮相对原生新增通过 3 场，退步 7 场，另有 4 场从跑完全程但超标变成碰框。用 `python "$z/losses.py"` 拆开 15 场变化，55 和 237 号只保留轮端或云台修正都能通过，合在一起速度 MAE 超过 0.1 m/s。见 `losses.json`。新种子现已用于诊断，不再拿来选权重。

- 首轮任务会话返回 143，日志已写完三组共 1,440 局。用 `python "$z/verify.py" "$z"` 换 8 线程复现通过状态或终止原因变化的 15 对，指标与保存的观测、残差、代价片段一致。训练、开发和两批测试的传感器种子没有重叠。再用 `python "$z/recheck.py"` 换 12 线程复跑全部 1,440 局，退出码 0，逐场指标完全一致，两份配对表逐字节相同，见 `verify.log`、`recheck.log`。重新运行 `bash "$z/check.sh"`，两套构建和 `reference/smoke.cpp` 通过，原生 117/117，训练构建 118/118（含 14 项采样与策略测试），工具 46/46。见 `check.log`。

复查第 237 场可在训练环境中执行 `PYTHONPATH=build-rl python rl/diagnose.py --actor reference/rl-v3b/feedback-0024.npz --split test --seed 910732 --index 237 --out run/v3b-recheck-237`。下一轮先在新训练工况上检查轮端、云台分别作用与同时作用时的速度误差，再换未使用的随机种子做独立验证。

## V3 第一轮 · 并行采样和残差 PPO · 2026-12-21

**保留 V2.1。** 残差 PPO 在独立随机集净增 7/480，但提前终止增加 4 场，标准混合路球距 RMS 从 4.55 增至 4.95 mm。暂不接入实驾。[训练记录和复测](docs/ResidualPPO.md)附冻结权重和逐场结果。

证据目录 `z=run/v3-0lLMWHKw`。先按上次交接的 `conda run` 命令复测，零残差 48,000 个物理步一致，见 `preflight.log`。本轮使用 D250、每轮 8 N·m、云台每轴 4 N·m，基准是 `mpc21 + recovery`。控制和评分都留在原生仿真，原程序默认值未变。

- 首次试跑时，单线程与并行结果相同，但 16° 路线速度 MAE 为 0.39492 m/s。新接口漏传了 MPC 的高速工况标志。同步 `MpcSettings.stress` 后复跑 `python "$z/timing.py"`，误差恢复到 0.09664 m/s。16 场共 256 s 仿真，1 和 12 个线程分别耗时 19.40 和 2.38 s，逐场指标与样本一致。见 `timing.log` 和 `timing-fix.log`。
- 用 `bash "$z/configure.sh"` 配置，构建 `traybot_rl` 和 `traybot`，再设 `export PYTHONPATH="$PWD/build-rl:$PWD/rl"`。`python rl/test_sampler.py -v` 通过 8 项，含原生命令行对照、半步长、提前终止和非零残差复现。见 `sampler-tests.log`。
- `python rl/train.py --updates 24 --out "$z/train"`，种子 20261221，12 线程，RTX 5080。288 个训练工况，856,021 个决策，仿真 4,280.037 s。累计采样 53.82 s，含更新 60.60 s。更新前 PyTorch 与 C++ 输出最大绝对差 3.73e−8，门槛 2e−5。见 `train/updates.jsonl`。训练数据没有使用原 2,619 场清单。
- `python rl/train.py --updates 24 --paired --out "$z/paired"`，同一组训练工况和噪声，额外减去 V2.1 同场回报。854,097 个决策，含基准复跑和更新共 112.47 s。两组都用 `python rl/evaluate.py` 对比第 8、16、24 次更新，开发集种子 81021，48 场。两次基准记录逐字节相同。选定同场比较第 16 次更新，开发集 26 → 28，见 `dev-paired/summary-1.json`。
- 固定 `w=reference/rl-v3/paired-0016.npy`，核对 `frozen.sha256`。`python rl/evaluate.py --actor "$w" --split test --seed 910731 --count 480 --out "$z/test"`，299 → 306，新增 11、退步 4，碰框 25 → 22，倾角越界 30 → 37。换 8 个线程重新验证所有通过状态或终止原因变化的 24 对，指标、实际保留的观测与残差片段均一致。见 `test/`、`replayed-final.log` 和 [480 场对照](reference/rl-v3/test.tsv)。
- `python rl/evaluate.py --actor "$w" --split routes --out "$z/routes" --jobs 8`，两组都通过 16/16。原生组与历史 D250 数据的球距和跟踪指标一致。另用 6 线程复跑，逐场表完全一致，见 [16 场对照](reference/rl-v3/routes.tsv)。未复跑整套 2,619 场，也未改动桌面或手柄控制。原生 117/117，训练构建 118/118，含 10 项采样与更新测试。见 `plain-ctest.log`、`rl-ctest.log` 和 `check-ppo.log`。

- 验证后用 `python "$z/channels.py" "$z"` 拆开两组输出。第 34 号双轮直角槽只留轮端残差时 6.979 s 碰框，只留云台残差时通过，见 `ablation.json`。后续可对照轮端修正、支点加速度与球距峰值。独立集 910731 已用于评估，后续调参请换新留出集。

复测当前权重可在已激活的环境中运行 `PYTHONPATH=build-rl python rl/evaluate.py --actor reference/rl-v3/paired-0016.npy --split routes --out run/ppo-recheck`。

## V3 准备 · 训练环境与零残差 · 2026-12-21

已在原有的 `traybot` 环境装好训练工具，原生程序和默认控制器保持不变。D250 标称转弯时，给 V2.1 加四路零残差，两种积分步长下都复现了原轨迹。尚未训练 PPO，也没有新的路测通过率。换机步骤见[训练环境自检](README.md#v3-训练环境自检)。

- 本机证据目录 `z=run/rl-env-jcXnzoj1`。Python 3.12.16、PyTorch 2.16.0+cu132、pybind11 3.1.0、TensorBoard 2.22.0。用 `bash "$z/prepare.sh"` 固定原有 16 个包并校验下载，再用 `python -m pip install --no-index --find-links "$z/dist" --only-binary=:all: --report "$z/installed.json" --no-cache-dir -c "$z/pins.txt" -r requirements-rl.txt` 安装。新增 38 个包，原有版本全部保留，包括 setuptools 84.2.1。`pip check` 通过。清理下载和临时构建后，环境占用从 508 MiB 增至 6,199 MiB。
- `python tools/check_rl.py` 在 RTX 5080 上用种子 42 的合成数据做 5 次 Adam 更新，损失从 0.447666 降到 0.324688，TensorBoard 读回一致。用 D250、830 mm、每轮 8 N·m、`mpc21 + recovery`，种子 0，跑 16 s 标称转弯。每 5 ms 给一组残差。1 和 0.5 ms 步长分别对比 16,000 和 32,000 步，力矩请求、限幅、实发值、位置、速度和终止状态逐步相等。改用 0.01、−0.02、0.03、−0.04 N·m 做负对照，两次都在第 5 ms 检出四路请求的预期差值。见 `probe-final.log`。
- `bash "$z/baseline.sh"` 复查上次的 16° 混合路线。V2.1 速度 MAE 0.09664 m/s，轮端版 0.10331 m/s，后者仍超过 0.10 m/s。两份回放逐字节匹配后清理副本，保留指标、输入和摘要。`cmake --build build --parallel` 后运行 `ctest --test-dir build --output-on-failure --parallel 3`，117/117 通过。`reference/smoke.cpp`、9 项机械测试和 46 项工具测试通过。见 `baseline.log`、`ctest-final.log`、`design-final.log` 和 `tools-final.log`。

在 `TrayBot-C/` 下复测可运行 `conda run -n traybot env -u PYTHONPATH -u LD_LIBRARY_PATH PYTHONNOUSERSITE=1 python tools/check_rl.py`。当前自检只把预先给定的残差送入仿真。策略按观测在线出力、并行采样和训练效果还需单独验证。

## V2.2-B / C 云台前馈与联合验证 · 2026-12-21

本轮控制试验结束。默认控制器仍为 V1，单独指定 `--controller mpc21` 仍运行 V2.1。D250、每轮 8 N·m、云台每轴 4 N·m，原速度指令和验收窗口不变。全量最高 2,399/2,619，尚未达到 93%。[试验记录与复测命令](docs/WheelAllocation.md)和[配对指标](reference/d250-wheel-study.json)随源码保存。实验目录仍为 `z=run/v22a-72R3JSbC`。

- 轮端拆分对照见 `damping-*`、`distribute-*`。仅补偿比仅分配多通过 16 场开发工况，但 16 条标准混合路的平均球距 RMS 从 V2.1 的 4.55 增到 5.10 mm。云台前馈直接叠加到力矩的两版，在 236 场开发对照里与轮端联用均从 205 降到 202。改在盘面参考受限前补偿后通过 204。见 `b1-*`、`b2-*` 和 `b3-*`。
- 用 `python tools/model_study.py coupled --baseline "$z/nominal" --full --tmp /dev/shm --jobs 12 --exe "$z/b3" --out "$z/coupled-full"` 跑联用版，2,394/2,619，新增 23、退步 12。常规 567/567，标准混合路 16/16，平均球距 RMS 4.53 mm。倾角越界 57、碰框 22。联用时有入段记录的非平地工况最大速度差 0.02887 m/s，平均增加 0.00015 m/s。轮端版同组实测速度完全一致。
- 两批新随机路况各 480 场。生成种子 2026122102 和 2026122103。两批合计，V2.1 通过 719/960，轮端和联用各通过 736/960。两种方案均净增 17 场，稳球精度没有一致改善。第一批见 `independent/`、`coupled-independent/`，第二批见 `fresh-allocation/`、`fresh-coupled/`。最终程序共重算 209 个工况与版本组合，覆盖所有翻转和标准混合路，见 `verified-a.json`、`verified-c.json`、`verified-joint.json`。
- `bash "$z/motion.sh" allocation "$z/motion"`，另跑 `pivot`、`coupled`。三组 M3 直行、转弯、制动、蛇形均通过。标称转弯球距 RMS/峰值分别为 1.794/5.738、1.673/5.686、1.673/5.686 mm，门槛 30/100 mm。M4 种子 0～19、1 和 0.5 ms 下各 20/20，门槛 18/20。核对 150 条回放后清理可重建的逐帧记录，保留指标和摘要，见 `motion-verified.json`。接口自测通过。用 `cmake --build build --parallel` 和 `ctest --test-dir build --output-on-failure --parallel 4` 复测，桌面版换用 `build-ui`。无窗口 117/117、桌面 121/121，见 `logs/final-ctest-*`。本轮未改图形或手柄，未做实体试驾。
- 提交前按[工程手册的四组示例](README.md#在同一条路上对比-v21-和-v22)复测 12°、20 mm 高差、1.2 m/s 路线，种子 0。四组全过，联用版 16,000 帧重积分一致。逐组指标在 `run/compare-v22-5FwY3q8i/`，命令、日志和回放核验结果在 `run/publish-MD4h7JaT/`。

下一条可直接复现的命令为 `./build/traybot road --headless --controller mpc21 --control-study allocation --terrain route --grade-deg 16 --relief-mm 15 --length-m 6 --target-mps 1.6`。本机复跑速度 MAE 0.10331 m/s，超过 0.10 m/s，返回 1。去掉试验开关后 V2.1 为 0.09664 m/s，返回 0。两份回放摘要均与全量一致，见 `$z/last/`。后续可从这个速度退步和标准混合路的球距退步继续分析。未启动 V3 训练。

## V2.2-A 轮端分配 · 2026-12-21

从 `915a406` 冻结 V2.1，证据目录 `z=run/v22a-72R3JSbC`。复验上一轮 8° 路线，16,000 帧一致。用 `python tools/hardware_study.py --hardware d250 --wheel-nm 8 --jobs 16 --tmp /dev/shm --exe "$z/traybot-base" --out "$z/nominal"` 复跑全量基线。复制到实验目录的程序需要设置 `export LD_LIBRARY_PATH="$PWD/.deps/mujoco-4.2.0/lib"`，首次漏设导致动态库加载失败，未计入仿真。新跑的 2,619 场模型与轨迹合并摘要匹配 `reference/d250-torque-v2.json` 的 8 N·m 组。通过 2,383 场，常规 567/567，16 条 1.2 m/s 混合路全过。

从上轮同摘要的 `run/audit2-20261221/nominal-final` 复跑全部 236 场失败，首轮表格在 `$z/diag/failures.csv`，两次复跑的冲击片段逐一核对相同后，只保留了 `$z/failures/` 下的副本。命令为 `python tools/wheel_diagnosis.py --baseline run/audit2-20261221/nominal-final --out "$z/diag" --tmp /dev/shm --jobs 8 --exe "$z/traybot-base"`。83 场仅速度失分的工况中 72 场主要低于指令。60 场倾角越界里，首项不可挽回的失分前 150 ms 内全部出现轮矩裁剪，55 场出现双轮同时离地。时间窗按各局首项失分对齐，并非一律以越界时刻为零点。

第一版在 448 场开发样本中从 212 场降到 205 场，新增 3、退步 10。另一组用种子 2026122111 生成 240 场，180 → 177。证据见 `$z/a1test`、`$z/dev` 和 `$z/a1dev`。加入车速与俯仰恢复后有 5 条混合路线退步。再按较弱一侧的承载调整补偿，开发组通过 228、182 场。详见[轮端与托盘联动试验](docs/WheelAllocation.md)。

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

本轮以 `c9833b5` 为对照，详见[逐项处理结果与复测方法](docs/AuditFollowup.md)。本机证据在 `run/audit2-20261221/`，可随仓库带走的配对结果在 [reference/d250-audit-study.json](reference/d250-audit-study.json)。已完成当前能执行的复查。保留 D250、每轮 8 N·m、云台每轴 4 N·m。没有启用限速保护或改变地形、倾角和评分门槛。

- 用上轮 `run/review-20261221/ui` 复验，16,000 帧相同。V2.1 的原清单通过 **2,383/2,619**，常规组 567/567。模型与回放摘要逐条匹配。按步首对齐局部跟踪误差后有 2,611 场局部统计变化，整段跟踪与判定均不变。全量路测之后又修复了离线回放取出迟到结果的时刻，最终构建抽查 205 场，包含试验中所有翻转场次，均与各自记录一致。见 `nominal-final/`、`reference-check.json`、`cross-version/` 和 `final-check.json`。
- 默认 830 mm、固定立柱质量。1 和 0.5 ms 步长下，M1 各 4/4、M2 各 5/5。M3 低速、标称与半步长闭环通过，水平和前馈对照均失败。标称球距 RMS 1.794 mm、峰值 5.738 mm，门槛 30、100 mm。速度和偏航误差 0.00408 m/s、0.00270 rad/s，均低于 0.1。末秒平均绝对速度 0.00454 m/s，门槛 0.05 m/s。直行、转弯、制动、蛇形共 8/8。M4 种子 0～19 通过 20/20，要求 18/20。见 `M1-*/`、`M2-*/`、`m3/compare.json`、`maneuver-*/`、`m4/outcome.json`。
- 5 组各 708 场的试验均使用同一对照，默认通过 672。姿态估计、饱和梯度、冲击恢复、偏航预测、转向调节分别通过 672、673、675、670、673。另用种子 `2026122101` 对 3 组正收益方案重跑 480 场。三次对照的轨迹摘要相同，默认通过 367，梯度、冲击和转向分别通过 367、366、365。保留默认控制。见 `observer/`、`gradient/`、`impact/`、`yaw/`、`steering/`、`holdout*/`。梯度试验最初在汇总时引用了已移出的变量，原始两组各 480 行均已完成。修复后用 `logs/recover.py` 核对逐项命令、型号、种子和记录摘要，重建汇总。8 组结果再由 `logs/summary.py` 从逐场记录复核。
- 驾驶 120 秒时，V2 第 1,325 次决策的预测源时间和离线回放错开一拍，物理结果相同。旧对照在 `endurance/v2-early-verify/rerun/mpc.csv`。修复后 V2、V2.1 各 12,000 次预测与动作逐项相同。V1、V2、V2.1 最低滑动秒为 57、53、59 帧，实时倍率均约 1.000，满足 30 FPS 和 0.99～1.01。见 `endurance/report.md`、`verified-delayed.json`。三次均使用键盘脚本。SDL 虚拟手柄通过，四个 XInput 槽位均返回 1167，未测实体手柄或跨屏分数缩放。
- WSLg、RTX 5080。8° 连续路段和回拨 3 秒的演示各 16 秒，最低 57、59 帧。实时和回放各 300 秒的零输入长测最低 59、58 帧，详见 `display/memory2/report.md`。带暂停、单步和两次截图的按键测试一度出现 1.023 秒帧间隔，后台编码后两次复测的最大间隔均低于 33 ms。见 `input*/graphics.json`、`rebuild/`、`ui/` 和 `clock/`。重置局按失败保留。
- 设计测试 9/9、工具测试 44/44、接口自测、14 项基线摘要、77 组原生装配校核均通过。空目录归档恢复时重新下载并校验了依赖，`bash restore.sh --gui` 首次通过 109/109 和 113/113。同步最后的回放修复和新增测试后，原目录及恢复目录分别通过无窗口 110/110、桌面 114/114。核心 ASan/UBSan 25/25。见 `logs/check2`、`logs/check3`、`logs/restore`、`logs/ctest5-*`、`logs/retest5-clean-*` 和 `logs/san5`。
- 清理前重积分复核 85 份记录，共 1,561,104 帧，见 `verified-final.json`，两分钟驾驶另计。保留三份驾驶记录、两份运动演示和标称 M3 原生回放，遥测与光幕 CSV 经逐字节核对后无损压缩。其余已验证记录保留配置、摘要、输入与指标，逐帧复查需重新生成。清理后本轮约 489 MiB。

下一条复现命令可直接检验 V2 的迟到记录。新机器上先按[复测方法](docs/AuditFollowup.md#复测方法)生成驾驶记录。下一项控制实验可分别检查冲击时的差动力矩和纵向补偿，继续把稳球与跟踪分开统计。

```bash
./build/traybot replay --verify --run run/audit2-20261221/endurance/v2
```

## 审核修复 · 2026-12-21

以提交 `51c386f` 为对照。新实验放在 `run/review-20261221/`，没有覆盖旧结果。旧程序跑 D250 12°、20 mm 连续路段，速度 1.2 m/s，球距峰值 35.84 mm，16,000 帧回放一致。传感器第 2 版改用电机时钟交付光幕，延迟、丢帧、边缘误判各用独立随机序列。初始姿态、物理参数、控制器、指令和合格线不变。

本轮结果见[审核修复与复测](docs/ReviewFixes.md)。D250 配 V2.1、单轮 8 N·m 通过 **2,383 / 2,619**，常规组 567 / 567。6、7 N·m 分别通过 2,360、2,377 场。三档共 17 场结果翻转，新旧配置各复跑一次并另抽查 66 场，100 条回放与相应版本一致。完整路测用 `tools/hardware_study.py --group original`，按 8、7、6 N·m 依次跑，16 个并发，临时文件放在 `/dev/shm`。逐场数据见 `n8/`、`n7/`、`n6/` 和 `paired-exact.json`，汇总见 `reference/d250-torque-v2.json`。原始选型数据仍在 `reference/d250-torque.json`。

两项模型试验都用了 8 N·m 组的相同 708 个工况和种子。原配置通过 672 场。旋转滚球修正通过 669 场，按车重和轮径缩放负载补偿通过 673 场。后者多过 3 场陡上坡，丢了 2 条 16° 混合路线。两项均保留为实验选项，未改变默认控制律。证据见 `rolling-yaw/`、`scaled-load/` 和 `reference/d250-model-study.json`。

- 设计测试 9/9、工具测试 41/41、C++ 接口自测、14 项基线摘要和 77 组原生装配对照均通过。无窗口 CTest 101/101，桌面版 105/105。打包后在空目录使用现有依赖重建桌面版，105/105。日志在本轮目录的 `logs/check`、`logs/python-final`、`logs/ctest8-*`、`logs/clean`。未重装系统包或重新下载依赖。
- M3 低速、标称、半步长闭环均通过，标称球距 RMS 1.79 mm、峰值 5.74 mm，门槛为 30、100 mm。速度误差 0.0041 m/s，偏航误差 0.0027 rad/s，门槛均为 0.1。末秒平均绝对车速 0.0045 m/s，门槛 0.05 m/s。只保持水平和只用前馈的对照均失败，保留在 `m3/compare.json`。四种动作两种速度 8/8。M4 固定种子 0～19 通过 20/20，门槛 18/20。见 `maneuver-*/outcome.json` 和 `m4/outcome.json`。
- 8 ms 云台滞后的上坡试验没有饱和，事件与各轴限幅时长均为零。见 `lag/`。复测 39 份记录共 602,076 帧后清理了重复大文件。已精简的目录保留模型、输入、指标、事件及摘要，逐帧数据需用相同配置重建，详见 `verified.json`。
- 两轮 8° 混合路段演示均为 RTX 5080 硬件渲染，平均 60.05 FPS，最低连续一秒 59 帧，实时倍率约 1.000，满足 30 FPS 和 0.99～1.01。正常运行观测到约 +0.90 秒时钟跳变，进程内回拨 −3 秒后仍逐帧一致。见 `ui/`、`clock/`、`logs/gui-test`。屏蔽外部字体仍可导出三帧。SDL 虚拟手柄断开、重连通过。没有做实体手柄测试、跨屏缩放或 300 秒显存长测，本次只覆盖了软件输入及短时运行。

以下命令用新目录复跑本轮构建和闭环验证。完整批测命令见[复测方法](docs/ReviewFixes.md#复测方法)。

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

下一步最值得解决的是过槽时的稳球精度。车轮扭矩从 6 提到 8 N·m，车身调整更快，托盘短时间内跟不上。单独把云台调快 25% 后，16 条标准混合路线的平均球距 RMS 从 4.55 增至 4.74 mm。当前保留原云台参数，试验中的轮端反馈也保持关闭。详见[底盘选择](docs/Chassis.md)和[过槽曲线](docs/Torque.md)。

复现原车用 `--hardware base`。复现 D250 的另外两档用 `--wheel-nm 6` 或 `--wheel-nm 7`。下文按时间保留各阶段用过的命令和当时的结论。早期记录里的“默认”指当时的配置。原车发布版为 `v2.0.0`，报告和回放的恢复办法见[换机与存储](docs/Restore.md)。

工程根目录为 TrayBot-C。2026-12-19 首次实施，Ubuntu 24.04 WSL2，GCC 13.3，CMake 3.28，Ninja，24 个逻辑核。原始解压目录无 Git 元数据。保留 results/，原始文件摘要见 run/setup/baseline.sha256。

## 环境与预检

已阅读项目约定、PROMPT、设计与运行规格，开始环境搭建。下一条复现命令为 README 中的 C++20 接口自测。尚无整车实测结果。

预检通过。官方 4.2.0 Linux x86_64 发布包在 .deps/mujoco-4.2.0，来源与摘要见 run/setup/mujoco-release.json，校验通过。执行 `conda create -y -n traybot --override-channels -c conda-forge python=3.12 pip` 后使用该环境 `python -m pip install -r requirements-check.txt numpy==2.3.5 scipy==1.17.0 matplotlib clang-format`。版本见 run/setup/requirements.txt。

- `g++ -std=c++20 -Wall -Wextra -Werror -pedantic reference/smoke.cpp -o run/interface-test && run/interface-test` 通过，run/setup/smoke.log，仅验证接口。
- `python -m unittest -v test_design` 6/6，run/setup/unittest.log。
- `python check_design.py --all --out run/preflight` 十组 detail.json 对原始基线逐字段通过（绝对 1e-8、相对 1e-6）。
- `python check_design.py --height-mm 780 --mode linear_density --out run/h780` 通过，轴高 690 mm，立柱 280 mm，总质量 14.667 kg。下一步构建 M0 原生程序。

## M0 装配与物理检查

首次 Release 构建命令 `cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ROOT="$PWD/.deps/mujoco-4.2.0" -DTRAYBOT_GUI=OFF -DBUILD_TESTING=ON`，`cmake --build build --parallel && ctest --test-dir build --output-on-failure`，5/5 通过。含纯控制、接口、各夹具加载、十组及 780 mm 离线对照与原生物理测试。

默认 830 mm，fixed_mass，无扰动。run/setup/m0.json 与 verify.xml 记录第一版物理检查。全释放 nq/nv/nu 为 18/16/4，总重 15 kg，重心高 357.741 mm，O 高 740 mm。25 组姿态、238 对连续角域间隙下界 4.279803 mm ≥3 mm；静止各轮法向力 73.575 N，4 路脉冲方向通过；5° 下坡 0.610620 m/s²（理论 0.610713，允许相差 10%），末滑移 0.0000373 m/s。WSLg 上 Studio 的 OpenGL 后端先后出现 Wayland 限制与 GLXBadFBConfig，改用软件 Vulkan。首个视图隐藏托盘，已将盘面与边框调整到默认可见的显示组 2。下一步默认 H 锁盘固球，四组释放 10 s。

## M1 默认高度双轮站立通过

原始平面 K 不变。首次 `./build/stand run/stand-01` 四组均站立 10 s，但 ±5° 在 2 ms 时估计为 ±8.365°，每轮请求 4.979 N·m，实发限至 4。首拍加计近零，接触建立时垂直比力达 12.27 m/s²。修订前使用固定 g 做首拍归一化，修订后跳过尚未建立比力的区间，按测得的竖直比力归一化。未注入初始角或外力。`./build/stand run/stand-02` 峰值 2.831 N·m。诊断数据保存在 run/stand-01、run/stand-02。

正式复现 `./build/traybot test --stage M1 --headless --height-mm 830 --out run/M1-first`，`python tools/curves.py run/M1-first`。锁盘、球固定在托盘中心，fixed_mass、种子 0、1 ms。4×10000 帧，日志无丢失、无饱和。run/M1-first/summary.json，tilt±3、tilt±5 各子目录含命令、模型、轨迹、曲线、回放。末 2 s 的绝对最大值如下。

| 初始角 | 俯仰 °（<0.5） | 速度 m/s（<0.05） | 末段轮矩 N·m | 全程峰值 N·m |
|---|---:|---:|---:|---:|
| ±3° | 0.000620 | 0.00000984 | 0.0000589 | 1.693 |
| ±5° | 0.001028 | 0.00001506 | 0.0000976 | 2.831 |

M0 Studio 整车截图 run/setup/studio.png。下一条命令为 `./build/traybot test --stage M2 --headless`，固定底座验证。

## M2 固定底座、双轴和自由球通过

`./build/traybot test --stage M2 --headless --out run/M2-first`，830 mm fixed_mass，种子 0，1 ms。五初位均回中，但 +60 mm 首次异常在 65 ms，关节角加速度尖峰达 174.53 rad/s²。固定底座与世界焊接后出现 fork_left/stub_left、fork_right/stub_right 的零距摩擦（run/setup/contact-inspection.log）。按装配表仅为四对同轴配合面分配互斥碰撞位，保留其他碰撞与独立 238 对检查。没有更改增益、额定扭矩或装配尺寸。

`./build/traybot test --stage M2 --headless --out run/M2-seats` 五局通过（run/M2-seats/summary.json）。依次 ±X、±Y、对角的 15 mm 内持续 2 s 进入时刻为 1.154、1.154、1.698、1.698、1.677 s，均 <5 s。最大角加速度 7.192 rad/s²，最大球接触力 1.330 N。原始单轴最差 RMS 0.723 mm ≤2 mm，当前估计最差 RMS 0.739 mm，速度 0.0261 m/s。11/11 CTest 通过，见 run/setup/m2tests.log。下一步全释放低速 16 s 轨迹。

## M3 全释放首轮

`./build/traybot test --stage M3 --headless --out run/M3-first`。默认 H=830，fixed_mass，种子 0，启停 2/11 s，6/9 s 按 1 rad/s²、4 rad/s³ 进入左转和回到零偏航角速度。两局存活 16 s，但两局偏航 MAE 都约 0.597（要求 ≤0.1 rad/s）。标称速度 MAE 0.126，末秒 0.091 m/s，球 RMS 42.09 mm。首次低速失败原始数据在 run/M3-first/low/，标称见 nominal/。6 s 后两轮差模约 0.77 N·m，实测偏航仅 0.0034 rad/s。圆柱两端接触的转向阻力需验证。

### M3 排查与复测（默认高度，种子 0）

以下均为 `./build/traybot test --stage M3 --headless --out run/目录名` 的独立数据。每次仅改变所述项，原始调试快照在 run/tuning。所有 16 s 验收窗口不变。

- M3-yaw 按两边缘接触的摩擦矩给差模前馈 μMgw r/(2b)，b 为轮距。标称偏航 MAE 降至 0.0198 rad/s，但速度仍失败。
- M3-equilibrium 加入持续加速度对应的车身俯仰与轮矩平衡点，首次两局同时通过。但低速峰值 82.64 mm，标称车身角加速度达到 30.74 rad/s²，最大滑移约 0.09 m/s。
- M3-imp1 将 impratio 10 降至 1，标称滑移仍 0.074 m/s。M3-contact 仅将轮地 solimp 从 .95 .99 .001 改为 .55 .65 .001，标称滑移降至 0.0085 m/s。M3-ramp 将转向摩擦前馈的线性过渡由 0.01 放宽到 0.255 rad/s。摩擦系数未改。
- M3-gyro 用盘面陀螺补偿局部球速中转动项，低速球峰值 47.46 mm。M3-gain2 将球环 ωn/ζ 从 2.5/0.9 调为 2.0/0.85，低速 37.15 mm，标称仍 43.93 mm。
- M3-flat 依据平面 D 改用 s=x+Lθ 规划姿态和轮轴运动，三阶因果平滑，低速与标称峰值为 20.11/28.04 mm。M3-trans 加偏心平移力矩补偿，标称球 RMS 从 10.53 降至 9.43 mm。
- M3-c009 仅轮地 solref 时间常数由 5 ms 延至 9 ms，标称车身角加速度峰值从 10.24 降至 1.70 rad/s²。M3-c009-ramp 适应轮胎切向柔度将摩擦过渡改为 0.41 rad/s，标称偏航 MAE 从 0.0154 降至 0.00539。M1-c009 调整接触后观测到启动滑移使估计过冲，M1-align 将姿态初始化改为先积累 10 ms、一次校正再切入低增益融合。四组均通过，峰值 3.222 N·m。
- early-lowNom 低速/标称均通过，球 RMS 5.88/9.19 mm，峰值 24.11/24.32 mm。标称速度/偏航/末秒误差 0.00296、0.00539、0.00096。early-half 仅加 `--dt-ms 0.5`，两局仍通过。early-level 与 early-feedforward 分别加 `--tray-mode level`、`--tray-mode feedforward`，标称分别在 3.336/8.488 s 碰框。early-stress 加 `--stress`，3 m/s 和 2 m/s²，球 RMS 21.96 mm，峰值 64.96 mm。首轮结论待最终版本复核。

## M4 首轮

`./build/traybot test --stage M4 --headless --seed-range 0:19 --out run/early-M4` 20/20 通过（目标 ≥18）。圆盘 30 mm 内面积均匀，初始 ±1° 等概率，延迟 5～15 ms 离散均匀，偶数左转、奇数右转。球最差 RMS 11.225 mm、峰值 32.185 mm。下一步五档高度两立柱模式和两组 K 独立验证。

`./build/traybot sweep --headless --all-heights --both-modes --out run/sweep-01` 10 个配置、190 局动态测试，全部通过，峰值 3.578 N·m，无饱和。见 run/sweep-01/sweep.json 及各配置的 recomputed、defaultK 目录。固定底座没有轮端反馈，M2 每配置只做一组。各高度重算 K 标称球 RMS 9.19～9.61 mm。下一步实时窗口、回放与性能对照。

## M5 图形与运行时首测

- 根据本机 4WIDS_agv/docs/MESA_SETUP.md、docs/issues/CAPTURE_MEMORY_GROWTH.md、slam/docs/acceptance.md、climbot_sim 2026-08-27 归档核对。WSL 上的桌面程序在子进程启动环境选择已部署的私有 Mesa 25.2.8，核验实际 GL_RENDERER、进程映射、构建收据。没有改动系统库和其他工程。原生 Linux 保留正常驱动。
- `./build-ui/traybot demo --out run/gui-first --speed 5 --screenshot` 物理记录与无窗口相同，但 mjr 逐件绘制只有 8.31 FPS。去阴影约 21 FPS。隔离检查 run/setup/rendercheck.log 显示 90 几何体约 35 ms，减少到 29 件约 10 ms；单独改抗锯齿、去轨迹未解决。保留 `--renderer native` 对照。默认沿用 mjv 场景、MuJoCo 相机和物理状态，以 OpenGL 实例化提交同类几何体，加上跟随车身的投影阴影。图形依赖仅 GUI 构建启用。
- `cmake --build build --target clock_step` 后将 `LD_PRELOAD="$PWD/build/libclock_step.so"` 仅用于测试进程。`./build/traybot demo --speed 1 --headless --out run/clock-checked` 与 `./build-ui/traybot demo --speed 1 --out run/gui-clock` 各模拟 CLOCK_REALTIME 后跳 3 秒。真实耗时 16.000095/16.000072 s，图形 60 FPS，RTX 5080 D3D12，回放逐帧等同正常时钟。测试没有改主机时钟。下一项为连续窗口内存观察和多次性能验收。

- 20/20 CTest 通过。run/setup/alloc.log 中独立运行 `./build/allocation_test`，16,000 步控制、估计、物理、评分的 C++ new、链接期 malloc 包装与 MuJoCo 分配钩子计数均为 0。队列压力测试 100,000 帧，逐帧检查内容和所有权。两个不同几何中心的光幕位图和历史相同，控制输出逐次相同。

### WSL 窗口稳定性与交互复核

- `./build-ui/traybot replay --run run/gui-clock --speed 0.1 --out run/soak-160` 使用 RTX 5080 D3D12，共显示 9584 帧，160 s 内平均约 59.9 FPS，含启动最低滑动秒 43 帧，帧间隔 P99 为 19.67 ms。run/soak-160/display.csv 中 2 s 后进程 RSS 最大与最小均 205096 KiB。该观测限于本次时长和 Linux 进程，不能排除更久运行或宿主显存增长。
- `bash run/setup/input-test.sh input-1` 通过窗口 ID 和进程号定向发送测试按键。15 s 前进、左转、松键和倒车无碰框或倒地，峰值球偏距 29.01 mm。`./build/traybot replay --run run/input-1 --verify --out run/input-1-verify` 重新积分 15000 帧无差异。轮询漏掉部分短按，改为 GLFW 按下回调与长按状态分开处理。SDL2 检查 `./build-ui/traybot drive --input gamepad --duration-s 1 --out run/gamepad-1` 提示没有可用手柄，未测实体输入。

- `./build-ui/traybot bench --out run/bench-01` 各预热一次，正式 5 次。无记录、带异步记录、GUI 实时平均倍率分别 105.79、103.69、0.999995。每局 16 s，RTX 5080 上平均约 60 FPS，最低滑动秒 59 帧。全部记录逐帧相同，无丢失。基准增加 GPU 软件后端拒绝、滑动秒 30 FPS 下限，实时倍率另用 1±1% 检查。
- `bash run/setup/input-test.sh input-2` 复测短按，742 ms 暂停、单步一次至 743 ms、恢复，两张视图 run/input-2/view-8741.png 和 view-9601.png，重新积分 run/input-2-verify/ 逐帧一致。`./build-ui/pad_tests` 通过 SDL2 虚拟手柄左摇杆和拔线，行驶 5 s 时断开，峰值速度 1.276 m/s，峰值偏航 0.616 rad/s，末秒 0.00143 m/s，球峰值 25.83 mm。虚拟手柄不是实体测试。
- `./build/traybot test --stage M3 --headless --seed 0` 分别加 `--edge-error 0.1`、`--drop 0.1` 和 `--jitter-ms 5`，见 run/noise-*/summary.json。标称球 RMS 分别 9.22、9.30、9.36 mm，低速与标称均通过。抖动时丢弃 382 个迟到样本。额外 `--drop 1` 无有效观测，60 ms 开始限速，全程保持平衡，标称速度 MAE 1.2 m/s，判为失败，未将无测量的感知误差记为零。
- 状态误差窗口按积分前的 t 严格取左闭右开，新增轴心加速度包络计时、各电机即时可用力矩余量、每次光幕采样的 320 位遮挡信息和每次起步的 qpos/qvel。增加初态无穿透、摩擦、连接关系与四对配合面碰撞掩码检查。下一项为窗口重置与换高、独立构建复测。

### 复位与继续改善球的偏距

- `bash run/setup/rebuild-test.sh rebuild-1` 全释放 0.5 ms，825 ms 暂停、单步至 825.5 ms，1.142 s 按 R。下一局 0.9275 s 时切换高度。两局终止皆为 reset 与失败，第三局 780 mm fixed_mass 16 s 通过，球峰值 25.07 mm。三份 `replay --verify` 在 run/verify-run-rebuild-1*，无差异。发现 R 使用米换算毫米时末位漂移，已改为保留配置原值。Clang 18 AddressSanitizer 和 UndefinedBehaviorSanitizer 19 项（排除另行验证的分配钩子）与 M3 两局通过，见 run/setup/san-*.log 及 run/san-m3。追加同种子和抖动重置、任意高度、隐藏扶正、部分缺测测试后，Release 24 项通过。
- `./build/traybot test --stage M3 --headless --out run/center-0` 确认标称 Y 峰值 24.186 mm 出现在约 7 s，偏航建立时盘面横滚滞后。仅在前馈与闭环计算指令法向的横滚角速度，给定角速率乘原 PD 阻尼增益，未对量化测量作差分。run/center-bank 标称 Y 峰值 12.360 mm，球 RMS 9.191 降至 7.221 mm。低速 Y 峰值 5.821 降至 3.054 mm。下一项为分项验证纵向轴心加速度补偿。实验源码与数值保存在 run/tuning。

### V1 控制参数冻结

2026-12-20，依据起步、制动、入弯轨迹改动前馈。见 run/tuning/pilot.py、lead、pivot、roll、bank2、cross、timeconst 等独立参数实验日志与 tsv，未改变运动要求、传感周期或评分门槛。单纯给纵向前馈正的相位超前，+45 ms 时低速峰值从 24.1 增至 27.7 mm，舍弃。默认高度按 0.18 m 的等效臂长补轴心转动，低速峰值降至 16.9 mm，0.36 m 时反而为 23.9 mm。最终用实际高度和质量矩阵计算等效臂长 hO−r−L，乘规划俯仰角加速度，不使用未来参考。依据指令计算俯仰目标关节速度和横滚速度，后者系数 1.75。三阶参考滤波单级时间常数由 85 ms 调至 120 ms，折中交互延迟和峰值，保留原 LQR、反馈增益与额定力矩。

`./build/traybot test --stage M3 --headless --out run/center-nominal` 两局通过，低速 RMS/峰值 2.301/8.187 mm，标称 3.312/8.778 mm。run/center-seed 20/20，run/center-stress 3 m/s 通过。新建 build-v1-core 和 build-v1 重跑，纯控制 7/7，完整无窗口 24/24，见 run/v1/logs。无环境变量与可用 PATH 也能通过 M3，回放摘要相同。首次桌面干净构建发现曲线坐标范围引用循环外变量，按历史负向最小值自动决定坐标范围，已修正。桌面重建目录为 build-v1-window。

`BIN=./build-v1/traybot bash tools/acceptance.sh run/v1/tests` 共 26 条命令均返回预期状态，含 100% 丢帧验收必败的反例、五档两模式、压力、积分半步、回放和不限速基准。命令与实际退出码见 run/v1/tests/logs。下一步复核 GUI 及生成汇总。用户已明确要求 V1 冻结后继续 Roadmap 第 2 节线性 MPC，之后两版均测试上坡、下坡与起伏路。实体手柄暂缓。

### V1 交付复核

- 2026-12-20，`build-v1-window` 全新 Release GUI，25/25 CTest 通过。`./build-v1-window/traybot demo --speed 1 --height-mm 830 --screenshot --out run/v1/demo830` 与 `./build-v1-window/traybot bench --out run/v1/realtime` 通过。RTX 5080 D3D12，1440×900，正式五局平均约 60.05 FPS，最低滑动秒 59，RTF 0.999996。无窗口不限速 107.08×，异步记录 104.75×。记录均相同，日志丢失 0。
- 用 build-v1/libclock_step.so 注入进程内后跳 3 秒，run/v1/clock RTF 0.999994，逐帧一致。用 `GUI=./build-v1-window/traybot bash tests/rebuild.sh v1/rebuild` 和 `GUI=./build-v1-window/traybot bash tests/input.sh v1/drive` 验证暂停、半步单步、重建、改高度、驾驶、两组截图。两次重置按失败记录；同高度重置模型摘要一致，780 mm 新局峰值 8.705 mm 通过，键盘自由行驶 15 s 峰值 10.14 mm。各段回放重新积分无差异。虚拟手柄测试见 run/v1/logs/pad.log，断开后末秒速度均值 0.00261 m/s。未连接实体手柄，不推断实体通过。
- `python tools/curves.py run/v1/tests run/v1/demo830` 282 组图。`python tools/v1_report.py run/v1` 生成 [验收表](docs/archive/v1-flat.md)，包含全部 20 个种子和所有高度。十组动态共 190/190，轮矩最差 3.57775 N·m，最小余量 0.42225 N·m，最大轮滑 0.01458 m/s。选型包络越界与接触建立瞬态见报告。标称 level / feedforward 分别于 3.384 / 8.356 s 碰框，共同窗口内 RMS 42.496 / 5.437 / 2.810 mm，闭环完整 RMS 3.312 mm，半步差 −0.0243 mm。默认 M3 已满足全部门槛，结论仅限模拟。
- `GUI=./build-v1-window/traybot bash tools/video.sh run/v1/demo830 run/v1/media/full` 同样导出 kinematics（--illustrate）及两组速度的 level、feedforward 失败实录，共 6 部 MP4，30 FPS，已逐帧解码。V1 原生程序摘要见 run/v1/native.sha256。原始 results 校验未变。V1 实施完成，保留此版本进入 V2。

## V2 闭环预测与首次直行

`python tools/identify.py run/v1/tests/M3/nominal run/v1/tests/M3/low run/v1/tests/M4/seed11 run/v1/tests/stress/stress` 的拟合见 run/v2/identification.json。10 ms 偏航跟踪系数约 0.017，指令差分系数约 1.05，标称一步预测 RMS 由 0.00482 降至 0.00085 rad/s。闭环车身由离散 Ad、Bd、K 与规划三阶滞后线性化。保持 V1 内环，重构后 run/v2/first/classical 同种子标称回放逐帧相同。C++ 固定 40 步、4 个插值节点共 16 个变量的凸 QP，用消去独立非负松弛后的活动集牛顿法，预分配、热启动、限迭代。另有解析最优点与非有限值测试。

`./build-v2/traybot test --stage M3 --headless --controller mpc --maneuver straight --out run/v2/first/straight`，首轮标称球 RMS 9.56 mm，但速度 MAE 0.41839 m/s，停车 MAE 0.159，失败。1598 次求解均收敛，P99 约 105 µs。轨迹在 2.3 s 时参考已 0.09 m/s，下发只有 0.0212。原因是对已整形的下一拍速度目标再应用静止端点刹停距离，限速过早。改为只对速度边界计算刹停距离，运动目标受加速度和加加速度约束。保留 run/v2/first/solver.cpp 与失败数据。

- `./build-v2/traybot test --stage M3 --headless --controller mpc --maneuver straight --out run/v2/straight02` 速度 MAE 0.00360，停车 0.00116，两局通过。run/v2/turn02、m202、brake02、slalom02、stress02 分别为转向、固定底座、急停、换向与压力。各自通过，但标称球 RMS 4.247 mm，比 V1 的 3.312 mm 高。`python tools/prediction.py run/v2/turn02/nominal run/v2/brake02/nominal` 计算 10/400 ms 时域预测误差，标称 0.935 / 4.790 mm，急停 0.966 / 6.731 mm。
- 原本将恒加速度预测直接截到速度上限，造成预测加加速度瞬变。改为在可用的制动距离内平滑趋近限值。run/v2/forecast 的标称最大预测加加速度松弛从 75.81 降至 0.1735 m/s³，实发仍走单独的硬限幅。待按球误差和关节加速度选择代价权重。

### V2 参数与实测

- 40 步线性预测、4 节点，V1 内环和执行器保持。参数分组对照在 run/v2/tune/{position,speed,slew,gyro,robust,strong}.tsv。最终球位尺度 9 mm、速度 38 mm/s、相邻法向修正 5 mrad。先离线 run/v2/weights，再 `./build-v2/traybot demo --headless --speed 1 --controller mpc --out run/v2/clock`。异步求解 1598 次，P99 233 µs，RTF 0.999995，逐帧等于离线。1 µs 强制预算实验 run/v2/deadline 全部 1598 次超时，回退完成 16 s，RMS 3.312 mm。`replay --verify` 只恢复提交与超时事件，16,000 帧相同。
- `cmake -S . -B build-v2 -G Ninja -DCMAKE_BUILD_TYPE=Release -DTRAYBOT_GUI=OFF -DBUILD_TESTING=ON`，`cmake --build build-v2 --parallel`，`ctest --test-dir build-v2 --output-on-failure` 28/28。热路径分配三项计数为零。工程中的控制器实现、约束、速度边界和复测方法见 [MPC 说明](docs/MPC.md)。
- `BIN=./build-v2/traybot bash tools/mpc-acceptance.sh run/v2/final/tests` 25 条命令通过，含 190/190 批测、20/20 扰动及成对直行、弯道、急停与换向。V1 的两组标称自动轨迹与冻结版逐帧一致。V2 标称低速/正常 RMS 2.531/2.784 mm，峰值 8.004/8.695 mm；M4 最差 RMS 6.403 mm、峰值 32.319 mm；3 m/s 压力 5.214/11.347 mm。标称换向峰值从 14.193 降至 12.734 mm。急停从 25.107 增到 25.821 mm，未宣称全面优于 V1。400 ms 预测误差标称 4.213 mm，急停 6.729 mm。下一项为 V2 窗口基准及从实体碰撞几何生成坡道、起伏路、凸台、凹槽和凹坑的对照。
- 全新 `build-v2-window` Release GUI，29/29 测试通过。`./build-v2-window/traybot bench --controller mpc --out run/v2/final/realtime` 正式五局 RTF 0.999995，平均 60.05 FPS，最低滑动秒 59，5/5 与离线回放相同，无超时、过期或日志丢失。run/v2/final/media/mpc.mp4 已解码验证，279 组曲线与 [V2 对照报告](docs/archive/v2-flat.md) 已生成。V2 平地阶段完成。保留 build-v1*、build-v2* 及两份源包，接着验证上坡、下坡、连续起伏、小凸台、凹槽及凹坑。

## 真实路面扩展

应用户补充要求，先跑保留的两版，再根据真实仿真修订。默认沿 +X 直行，两轮圆柱、自由车身和自由球；路面几何写入 MJCF 并替换平面，几何参数不传给控制器。比较上坡、下坡、波浪、凸台、横槽、局部坑和同生成器平地。目标仍然执行 M3 的全部角度、球位和运动跟踪条件，另检查是否真实越过特征。测试会故意提高速度和障碍幅度直至有失败，范围以实测为准，不把极限探索计为常规全部通过。

- 第一轮 run/terrain/{first,first-mpc}。4° 上下坡、10 mm 起伏、10 mm 圆底坑均通过。10 mm 高、240 mm 长凸台，两版速度 MAE 0.128/0.132 m/s。10 mm 深、100 mm 宽直边槽，V1 峰值 148.19 mm，V2 在 6.313 s 碰框。配置均为 830 mm 固定质量、1 ms、种子 0、目标 1.2 m/s。保存全部原始记录。
- 加入物理表面射线、单侧覆盖、实际通过距离测试及离地、轮载、姿态诊断，`ctest --test-dir build-road --output-on-failure` 31/31。扩展原控制器对照 run/terrain/raw/{classical,mpc} 共 28/44 通过。V1 过双轮凸台 5.35 s 时，编码器速度 3.49 m/s，真值 1.05 m/s，估计俯仰误差 +0.206 rad。单侧凸台一轮先失载，空转反馈加大扭矩，继发偏航失稳。下一条复现 `./build-road/traybot road --terrain step --side left --stabilization standard --out run/terrain/check-raw-left`。将仅依靠现有传感器改进抗冲击能力并与同组原始记录配对。
- 抗冲击分组对照均为种子 0。run/terrain/gyro 在大轮速残差时暂时保留陀螺积分，同组 14/16。momentum 用俯仰角动量传播车速，isolate 用左右轮残差决定融合权重，均 16/16。只加滑移阻尼的 slip 反降为 15/16。加入横滚、偏航加速度补偿后的 roll 为 16/16。扩为 48 组后，roll_extra 37/48，heading 41/48，lever 对齐光幕速度与支点横移的频带，42/48。separate 解耦悬空轮与接地轮的力矩余量，43/48。
- 发现 V2 触发安全减速时对输入指令和 MPC 修正后输出作差，错误产生偏航率。例 `run/terrain/separate/mpc/step20right` 在 6.6 s 直行命令下请求 -0.60 rad/s。safety 单独修正压力工况恢复限速 43/48，derivative 使用相邻原始输入的差分，45/48。heading2 增强冲击后偏航阻尼，46/48。traction 过强的滑移阻尼使通过数降至 44/48，traction2 降低后回到 46/48。未通过的 2 组为 2 m/s 左轮过 10 mm 凸台，速度 MAE、偏心峰值均超限。
- 坡阻对照 `run/terrain/slopes_raw` 48/60，load 用观测的合成速度变化与俯仰重力矩估计持续负载，53/60。pivot 加入支点运动补偿，10° 上坡 V1 峰值从 50.36 降至 20.1 mm，V2 的 50 mm 高 1 m 波长起伏反而超过门槛，继续修正 V2 的预测方程。回归测试已扩充到 33 项，含失载、减速恢复与伪偏航。
- V2 加入持续负载平衡点、支点速度与伺服前馈后，run/terrain/loadedmpc 共 54/60，10° 上下坡峰值 10.0/8.7 mm，短波 50 mm 峰值 41.2 mm。26° 下坡和 30° 上坡发生触地，两版均计失败。加大横滚伺服带宽到 32 rad/s 的 bankfast 从 46/48 退至 45/48，未采用。tune 下的独立控制参数对照程序只读取同一 manifest，在原生环境完整积分 16 s 或到首次终止，另存冲击段浮点轨迹。早期 tune/damp 临时程序沿用旧的路面结构定义，连接新库后失败，结果全部作废。同步头文件后先核对两局完整结果，随后 tune/damp2 全部 220 局正常执行。临时对照不作为验收结果。
- 修正 V2 压力轨迹剩余加加速度分配以及偏航控制后，budget 48/48。resolution0 80/84，仅 2 m/s 单侧 10 mm 凸台提前 110 mm 后未满足车速跟踪。失载后适当让出差动转矩、按俯仰角速度抑制车身翻转，保持四路统一 4 N·m 执行限幅。完整原生日志 run/terrain/air，158/158 包含上述 84 组、48 组调试工况、转弯和连续颠簸等 26 组。run/terrain/flat-again 中两版低速、标称平路转向与改动前的回放哈希相同。run/terrain/repeat-original 对原始单侧凸台失败复现，首次帧差均为空。
- 加入独立的连续颠簸路径、路面横向网格、带符号转向、M4 初始扰动与 GPU 路面绘制，34 项 CTest 通过。已核对 GPU 斜面、单轮凸台图像和网格对角线交点。新一轮命令为 `python3 tools/roads.py --bin ./build-road/traybot --suite nominal combined geometry disturbed --out run/terrain/pilot --jobs 10`。
- pilot 592/594，只有 V1 的左右 12° 上坡转弯未过。持续横坡不能用横滚角修正球位目标。centerbank、bankmodel 对照中保留托盘真实中心作为目标，只在速度通道做支点运动的频带匹配，并让 V2 预测保留已测横倾。loadbank 和 splitbank 对照后，改为轮速差与偏航观测不一致时暂停坡阻估计。pilot2 的步长、网格和碰撞位置组 140/140，复合运动 57/58。V2 以 1.8 m/s 通过连续颠簸，最后一秒车速 MAE 0.19017 m/s，失败。压力轨迹没有可用的加加速度余量时保留前一拍修正量，run/terrain/jerk/mpc/rough10L6v1.8 降到 0.00258，峰值由 25.93 增到 30.20 mm。
- run/terrain/shockgain 的 2 m/s 左轮过 10 mm 高、240 mm 长凸台，起点提前 110 mm，V2 车速 MAE 0.10043867 m/s 判失败，峰值 88.96 mm。保持同一积分、碰撞和限幅，用 run/terrain/tune/contact 和 crossA、crossB、crossC 比较失载阻尼、横滚速度反馈和差动力矩。新增持续横坡、连续颠簸停车、单轮失载和抗冲击模式动态分配回归测试。下一项运行 `ctest --test-dir build-road --output-on-failure` 和原生全记录成对复验。

- 失载俯仰阻尼的饱和值从 6 增至 9 N·m 请求，按执行器连续能力最终限幅。单侧受冲击时加入车身陀螺滚速反馈并调整差动阻尼，run/terrain/inertialroll 66/66（含重复的提前撞台调试局）。`python3 tools/roads.py --bin ./build-road/traybot --suite nominal combined geometry disturbed resolution --out run/terrain/pilot3 --jobs 9` 两版各 367/367。常规各 60 局，最大 RMS 7.278/7.359 mm，峰值 27.914/34.771 mm。极端位置与网格中最差车速 MAE 达 0.09998 m/s，余量不足。
- 同版 `--suite limits --out run/terrain/edge1` 执行 1144 局，V1 为 368/572，V2 为 365/572。1.2 m/s 到 26° 上坡、24° 下坡通过，下一挡出现底盘触地。叠加坡道连续路面以及 Roadmap 第 5 节的 S 弯、急停、50 ms 定时外扰、盘内均匀附载和未知摩擦变化。仅在专用 road 测试中施加开环扰动，不传给控制器。run/terrain/logs/dyn.log 的冲量单测初版只取了电机周期末样本，漏掉半步积分的第一帧，并直接比较浮点数。改为逐物理步采样、核对每拍力与累计冲量，dyn2-build.log 42/42。定时扰动不参与任何常规验收。
- `python3 tools/roads.py --bin ./build-dyn/traybot --suite routes maneuvers impulses uncertainty --out run/terrain/extra --jobs 6`。坡道叠加颠簸 49/64、53/64，急停和 S 弯 24/30、30/30，冲量各 32/52，载荷和摩擦各 74/90。V1 在平面高度场以 3 m/s 换向，10.8 s 偏航指令 −0.60，实测 −0.923 rad/s，球峰值 135.42 mm。对照 tune/yawA、yawB 后，在 60 ms 低通偏航误差超过 0.06 rad/s 时保持 4 s 较强的速率反馈。tune/pitchA、B、C 分别对比双轮冲击、斜面和连续颠簸。降低轮速微分对支点补偿的增益至 0.20，俯仰陀螺反馈乘 1.5。发现 18 局 3 m/s 压力测试单独因停车超限，修正安全缓停后已重新追上平稳指令时仍二次平滑的问题。复测不更改接触参数、速度窗口、门槛和历史记录。


- 将左右轮失载差动力矩增益从 10 调至 11 N·m/(rad/s)，横滚惯性阻尼系数改为 1.5，侧倾极值附近按滚速给同向力矩留出最多 24% 的差动请求，依据 tune/crossD 单变量组合。43 项 CTest 全部通过。`python3 tools/roads.py --bin ./build-dyn/traybot --suite nominal combined geometry disturbed resolution routes maneuvers impulses uncertainty limits --out run/terrain/pilot4 --jobs 12`，常规及交叉验证 734/734，制动与 S 弯各 30/30，3 m/s 左向 S 弯球峰值 17.998/16.854 mm，第二转向误差 0.023/0.018 rad/s。此前仅停车失败的 18 局全部恢复，新增 5 局极限失败，净增加 30 局通过。单项极限 383/572、380/572，坡道叠加颠簸 51/64、53/64，未知参数 81/90、79/90，冲量均 32/52。保留 `--stabilization standard` 在 run/terrain/standard 对照，常规 47/60、49/60，坡道叠加颠簸均 8/64。
- 在 16° 坡道叠加 15 mm 颠簸的 1.2 m/s 工况，V1、V2 于 6.889、6.870 s 出现 drive_pack 触地。V1 在 6.19 s 已进入斜坡，地面负荷估计仍近零，取样到 6.61 s 车速 0.26 m/s，双轮均限幅。保留失败数据，比较轮速差抑制时间和坡阻估计保持。留出种子 1100～1119 尚未运行。


- `run/terrain/tune/loadA` 和 `loadB` 表明单纯缩短检测到轮速不一致后的负载冻结时间仍有触地。`liftA`、`liftB`、`liftC` 与 `match` 对照后，把负载拒收时间从 600 调到 25 ms，横滚阻尼仍保留 600 ms。垂直比力低于 5 m/s² 且沿当前行驶方向估出的持续阻力矩超过 1.5 N·m 时，按失载程度保留抗阻力矩。轮端请求仍经转速和连续 4 N·m 双重限幅。V2 预测与伺服中的支点、俯仰角速度增益同步。`build-dyn` 45 项 CTest 都通过。`python3 tools/roads.py --bin ./build-dyn/traybot --suite nominal combined geometry disturbed resolution routes maneuvers impulses uncertainty limits --out run/terrain/pilot5 --jobs 12`，V1/V2 均通过常规和交叉验证 367/367，制动和 S 弯各 30/30，16° 叠加 15、20 mm 颠簸在 1.2 m/s 均恢复通过。坡道叠加颠簸各 57/64，单项极限 383/572、381/572，未知参数 81/90、79/90，冲量各 32/52。60 局常规路况平均球 RMS 3.98/3.34 mm，最大球偏心 26.10/27.36 mm。时间、网格和撞入位置组最差球峰值 87.67/86.07 mm。
- 实现 `--sharp` 垂直边沿。实际 MuJoCo 分块箱体替代高度场，在单侧车道保留另一侧的完整平面。物理射线和动态测试已加入，`build-box` 46 项、`build-road-ui` 47 项 CTest 通过。`python3 tools/roads.py --bin ./build-box/traybot --suite sharp --out run/terrain/sharp0 --jobs 6` 直角台阶和槽共 552 局，187/276、194/276。10 mm 在 0.6、1.2、2 m/s 含提前、延后和减半步长的全部样本各 63/63。3 m/s 单轮撞击 10 mm 直角台阶均碰框。`run/terrain/sharp0/sharp/v2/step-10-left-v3` 左轮最长连续失载 530 ms，5.68 s 时右轮重新着地，偏航速度 1.80 rad/s，6.018 s 球越过 100 mm，6.131 s 碰框。`run/terrain/graphics-check/{sharp,route}/frames` 已检查实际离线绘制。下一步对照腾空时轮速分配，保留原始失败局和未使用的留出种子。
- 节约临时试验空间，`run/terrain/compress-lab.py` 使用 tar 和 zstd 无损保存早期调参批次中的 telemetry、ir、mpc、replay，`tar --compare` 逐项校验后才移除相同的临时副本。每局分数、事件、配置和命令保留在原目录。需要展开时例如 `tar --zstd --keep-old-files -xf run/terrain/pilot3/records.tar.zst -C run/terrain/pilot3`。基线、正式批次不受影响。汇总器已修正 V2 的最大松弛量数组长度，历史逐拍 mpc.csv 里原有全部 8 路，早期 metrics.json 仅汇总其中前 7 路。


- `run/terrain/tune-high` 同步 `build-box` 的头文件、库和控制器。`tune/high00` 中两版各 3 局和原始记录逐项一致。`airD` 中 96 组空中差速和俯仰分配都未解决 3 m/s 左轮撞 10 mm 直角凸台问题。`airB` 的 120 组附加制动中碰框 102，超倾角 18，未采用。`airC` 调托盘横滚反馈带宽附近的前馈与阻尼，没找到能让两版同时改善的参数。
- 对 3 m/s 通过长 220 mm 的左轮直角槽，`sharp0/sharp/v1/groove-10-left-v3-l0.22` 的左轮在 5.660 s 从 27.32 降到 24.66 rad/s，槽沿撞击后偏航速度达到 1.73 rad/s。V2 的对应速度为 30.16、1.35。`tune/dropA～E` 逐项比较悬空轮补偿、相邻轮耦合和限幅。给另一轮同步补偿虽能改善更深的槽，部分凹坑反而超过球距门槛，故只保留下落轮补偿。`dropE/8_3` 采用 8 倍轮距 × 滚速作为滑移目标、3 N·m/(m/s) 和最多 3 N·m 的请求增量。高难 50 局通过 33→42，最坏成功局峰值 96.36 mm。未放宽最终连续转矩和转速限幅。`cmake --build build-gap --parallel 10` 和 `ctest --test-dir build-gap --output-on-failure` 48/48，含前进、倒车与轮侧符号检查。
- `python3 tools/roads.py --bin ./build-gap/traybot --suite nominal combined geometry disturbed resolution routes maneuvers impulses uncertainty limits sharp --out run/terrain/pilot6 --jobs 12` 已启动。冻结后另测 `approach` 1200 局单轮细速度复验、`holdout` 400 局，均不参与调参。复核程序独立读取模型与回放，计算四路力矩 RMS 与峰值、1 ms 执行拍的可用量、半步保持、球距半径与在 5、10、15、30 mm 内占比，并按区间起点复算速度、偏航和停车。`run/terrain/logs/score-audit.log` 已独立核对 sharp0 和 pilot5 两批 43,382,366 步，原生与复算一致。


- `pilot6` 的常规与交叉验证各 367/367，常规 60 局最大 RMS 7.185/4.479 mm，最大球距 25.279/26.198 mm。坡道叠加颠簸 58/64、59/64，单项极限 393/572、395/572。直角组 6 局半步长运行虽到 16 s，但各丢 210～3331 帧，原生程序置 valid=false 并判失败，编排脚本以 2 退出，整批不当作交付验收。保留 `run/terrain/logs/pilot6.log` 与失败现场。根因是缓冲容量固定为 16,384 帧，半步积分时只够约 8 s，12 局并发写盘可能积压更多。
- 日志容量按仿真时间 16.384 s 预分配，增加无消费者完整存储测试，`build-gap` CTest 49/49。`python3 tools/roads.py --bin ./build-gap/traybot --suite sharp --out run/terrain/sharp1 --jobs 12` 整组重跑 552 局零丢帧，原有 546 个有效回放的哈希与新回放逐一相等，6 局原先无效的记录本次均完整通过。直角组 197/276、194/276。下落轮补偿相对 pilot5、sharp0 在常规组和探索组的全部 2902 局里恢复了 37 局，无通过转失败。10 mm 单轮直角槽长 220 mm 在 3 m/s 的默认位置可通过，10 mm 单轮直角凸台同速仍碰框。
- 在窗口和离线导出新增 6 号轮地特写，`--from-s` 和 `--until-s` 可截取实录局部，逐帧索引见 frame_times.csv，离线最高 240 个样本/s 供 1/8 倍慢放。`tools/road_video.py` 将同工况下两版 GPU 回放并排，读取原始二进制曲线与指标，终止时明确标注保留末帧。`run/terrain/movie-check1` 和 `movie-check2` 是编码解码检查。将 4 号俯视相机方位角从 90° 改为 0° 与托盘小图一致，`run/terrain/graphics-check/reframe` 已对照 6.200 s 的局部坐标 X −29.85、Y −17.67 mm，画面与小图都位于右下方。未改变任何运动数据。


- `run/terrain/tune-center` 对照 8 局与 pilot6 相同。`freqA` 在 V1 有持续负载时改变纵向稳球自然频率与阻尼比。对照 16 个代表工况，原参数平均 RMS/峰值 7.04/24.70 mm，2.3 rad/s、0.85 得 6.90/24.60 mm，但下坡峰值增大，继续提高到 3.5 rad/s 后存在新的失败。`freqB`、`freqC` 试验支点速度补偿和角速率带宽匹配，部分平均量改善，但上坡转弯与连续颠簸峰值增大，保留原控制律。`mpcRoad` 试验 12 种位置与速度代价尺度，现有 9 mm 和 38 mm/s 的平均 RMS 最低，为 5.05 mm。未用新种子调参。
- 正式复验。`run/release/logs/preflight.log` 的 `python -m unittest -v test_design` 6/6、`python check_design.py --all --out run/release/preflight` 与 `python check_design.py --height-mm 780 --mode linear_density --out run/release/h780` 通过，十组 detail.json 与原始文件字节相同。独立接口 `g++ -std=c++20 -Wall -Wextra -Werror -pedantic reference/smoke.cpp -o run/release/interface-test` 已运行通过。`run/setup/baseline.sha256` 复验通过。`run/release/engine.sha256` 为正式批次开始前的原生源代码、配置、测试和工况生成器摘要。干净构建目录 `build-final`、`build-final-ui`、`build-final-core`。
- 整组复现命令为 `python3 tools/roads.py --bin ./build-final/traybot --suite nominal combined geometry disturbed resolution routes maneuvers impulses uncertainty limits sharp approach holdout --out run/terrain/release --jobs 12`。共 2251 对，其中单轮细速度复验为首次执行，另有独立扰动种子 1100～1119。当前尚未获得该正式批次结果。


## 发布复验与路测结果

- 第一次完整构建的独立核心、无窗口、窗口分别通过 8、49、50 项 CTest。两版正式验收脚本在 `run/release/v1/tests`、`run/release/v2/tests` 内完成，分别 26、25 条命令。检查既有 `run/terrain/pilot6/impulses/v2/flat-0-both-v1.2-x+3-half` 的逐行复验时，发现半步积分的第二个 0.5 ms 记录未保持前半拍的控制诊断。`run/release/logs/diagnostic-before.log` 收录新增的 `Experiment.HalfStepHoldsControlDiagnostics` 首次失败。只有逐步复验模式的诊断标志错误，物理状态与下发动作一致。
- 在 `src/experiment.cpp` 于执行器更新时保存该拍的控制信息，补上 `tests/sim.cpp` 回归。控制器、动力学与评分未改，摘要见 `run/release/engine.sha256` 和 `run/release/corrected.sha256`。原失败局在 `run/validated/verify-pulse` 重新积分 32,000 步，模型、回放、日志、输入、光幕与事件逐字节一致。原版本的六局含一局碰框也在 `run/validated/frozen` 保持一致。Clang 18 地址及未定义行为检查通过 46 项测试，并在半步 V2 坡道颠簸上完成 32,000 步复验，见 `run/validated/logs/sanitize.log`。
- `build-proof` 与 `build-proof-ui` 是修正后的全新 Release 构建，50/50 和 51/51，日志 `run/terrain/logs/build-proof*.log`。其可执行程序分别和 `build` 及 `build-ui` 的 SHA-256 完全相同。`ldd build-proof/traybot` 无窗口、Python 和手柄依赖。`BIN=./build-proof/traybot bash tools/acceptance.sh run/validated/v1/tests` 和 `BIN=./build-proof/traybot bash tools/mpc-acceptance.sh run/validated/v2/tests` 已重新运行，26、25 条命令退出码均符合预期，包含规定失败的全丢帧对照。
- 正式路测 `run/terrain/release` 完成全部 4,502 局，退出码 0。每版常规 60、复合 29、装配变化 48、初始与传感扰动 160、网格与积分 70、未参与调参的 1100～1119 号种子 200 均全过，共 567/567。急停与左右 S 弯各版 30/30。V1、V2 在 60 局常规中平均球位 RMS 3.973 / 3.343 mm，最差瞬时偏心 25.279 / 26.198 mm，半径 15 mm 内时间占比均值 99.26% / 99.79%。
- 含全部压力档时通过数为 1791/2251 与 1794/2251。坡道与颠簸连续行驶 58/64、59/64，50 ms 冲量各 32/52，未知载荷和摩擦 81/90、79/90，全路面幅值扫描 393/572、395/572，直角箱体 197/276、194/276，单轮越障细分速度扫描 433/600、438/600。10 mm 凸台在 1.8 m/s 的少数组合失败，2.0 m/s 的 12 种入射组合在两种边沿和两套控制中又都通过。禁止把偶然通过的高速档解释为连续安全区间。1.2 m/s 时坡度每 2° 扫描到上 26°、下 24° 通过，再增 2° 车体触地。
- 运行 `python tools/road_report.py run/terrain/release --baseline run/terrain/standard` 和 `python3 tools/road_repeat.py run/terrain/release --out run/validated/road-replay --bin ./build-proof/traybot --jobs 12 --ram` 复核。在 16 局小组上两种复验模式已核对 256,000 步，无差异。复验目录保留对照结果，只删除本次生成且已比对相同的重复记录。WSL 对应 E 盘剩余约 46 GiB，使用内存临时文件并在本次生成的批次间用硬链接共享逐字节相同的文件。未通过有效性核对的记录、耗时差异和失败现场保留，原始 `results/` 摘要复核无变化。


## 冲击、位置与复验工具

- 正式路测的 `verification.json` 复核 2,251 对共 76,274,742 步。模型与回放摘要、初态、试验参数、参考指令、时间戳、下发限制、半步保持、速度和偏航窗口及全部评分均相符。用离线 Chromium 在 1440 和 390 像素宽度检查选择行、分页、按结果与地形筛选、排序、放大峰值、切换曲线、命令和空结果。无脚本错误，移动页无横向溢出。截图在 `run/terrain/logs/final-{desktop,mobile}.png`。
- `python tools/road_video.py run/terrain/release --gui build-proof-ui/traybot --out run/terrain/release/media` 输出 11 段同步 GPU 实录，共 72 s、1920×1080、30 FPS、2,160 帧，逐段和合成后完整解码，SHA-256 见 `media/receipt.json`。`GUI=./build-proof-ui/traybot bash tools/video.sh run/terrain/release/routes/v2/route-10-both-v1.2-l6-g8 run/terrain/release/media/v2-route --camera 1` 及对应 V1 各导出 480 帧。`python tools/curves.py run/validated/v1/tests run/validated/v2/tests` 生成 560 组轨迹。预测与实测时刻对照在 `run/validated/v2/tests/mpc-*/nominal/prediction.json`。
- `./build-proof/traybot demo --controller mpc --headless --speed 1 --mpc-budget-us 1 --out run/validated/v2/deadline` 触发 1,598 次超时，降级后全程通过，球 RMS 3.312 mm、峰值 8.778 mm。`./build-proof/traybot replay --run run/validated/v2/deadline --verify --out run/validated/v2/deadline-verify` 完整 16,000 步无差异。
- 正式速度扫描中 1.8 m/s 的 14 局失败均只超速度门槛，且都使用提前 90 mm 与 2201 号种子的组合。新增独立 phase 组拆分两个因素。原版生成器留在 `run/release/frozen/tools/roads.py`，`sha256sum -c run/release/frozen.sha256` 一致。重建命令与原 plan.json 的 4,502 条逐一相同，控制、评分和动力学冻结。
- `python3 tools/roads.py --bin ./build-proof/traybot --suite phase --out run/terrain/phase --jobs 5`，8 种车速 × 2 种边沿 × 2 种初态与传感组合 × 7 个障碍起点 × 2 版。V1、V2 完成 182/224、186/224，1.6 m/s 及以下五个离散档各 28/28。1.8 与 2 m/s 失败只超速差门槛，2.2 m/s 时有触地和偏心超限。`python tools/road_report.py run/terrain/phase` 和 `python3 tools/road_repeat.py run/terrain/phase --bin ./build-proof/traybot --jobs 6 --ram --out run/validated/phase-replay` 通过，448/448 局、7,127,217 步、354,327 个 MPC 周期，含 80 局物理或评分失败。与正式速度扫描重复的 48 局模型、种子和状态摘要相同。
- `python tools/road_impact.py run/terrain/release --phase run/terrain/phase --out run/validated/contact --jobs 4` 复算 708 局。V2 连续 10 mm 颠簸的原步长球接触力峰值 23.29 N、半步 20.38 N，10 ms 最大平均力 9.03 / 8.79 N。常规 71/120 局超过 2 N 的非冲击选型假设。`docs/Validation.md` 汇总各高度与冲击结果。`python3 tools/traces.py run/terrain/phase --jobs 4 --compress` 对 telemetry.csv 与 ir.csv 逐文件无损压缩，解压后逐字节复核再移除同内容展开本。C++ 回放依赖不变。`run/validated/packed-check` 在硬链接与压缩组合下，曲线、预测、辨识输出和 16 局原生复验均一致。
- 正式路测的第一次全量重新积分在 4,252 局后进程返回 143，保留 `run/validated/road-interrupted` 与 12 份未完成复验现场。内核日志无 OOM，无法根据退出码认定原因。没有完整总结文件，不作为全量通过证明。已在 `tools/road_repeat.py` 增加逐局回执、恢复检查和终止信号处理。当前在单独执行 `GUI=./build-proof-ui/traybot bash tools/benchmarks.sh run/validated/bench`，不和大批量计算同时跑。下一项在小组用主动中断验证恢复，再从全新目录复测 4,502 局。


## WSL 真实显示、计时与恢复

- `GUI=./build-proof-ui/traybot bash tools/benchmarks.sh run/validated/bench` 全部退出 0。使用 NVIDIA GeForce RTX 5080，D3D12，私有 Mesa 25.2.8。两种控制器分别在平地与 8° 连续坡道颠簸先预热，再运行计算、记录、窗口各五局。20 个正式窗口均符合平均和最低滑动秒 ≥30 FPS、RTF 误差 ≤1%。平地平均 60.05，颠簸 60.04，最低滑动秒均 59，RTF 均值 0.999995～0.999996。与对应无窗口全记录一致 20/20。V2 十局采用 15,980 次预测，无超时、过期、无解、无效。
- `bash run/validated/wsl-test.sh` 用 `LD_PRELOAD="$PWD/build-proof/libclock_step.so"` 只在测试进程注入墙钟后退 3 秒，坡道 V2 实测最大偏差 3.000000 s，RTF 0.999996、59.93 FPS，最低滑动秒 57，回放与正常时钟逐字节一致。实际驱动采样和自检命令见 `run/validated/clock`。未修改 Windows 时钟和设置。
- `./build-proof-ui/traybot drive --input keyboard --duration-s 300 --controller mpc --terrain route --grade-deg 8 --out run/validated/soak`，键盘无非零指令，测连续渲染与计时，不计为路面通行。300,000 物理步、18,015 帧，RTF 1.000000，60.00 FPS，最低滑动秒 59。回放复积分 300,000 步零差异。`python3 tools/performance.py run/validated/bench --clock run/validated/clock --soak run/validated/soak --device-csv run/validated/device/samples.csv` 输出 66 行分项计时和报告。`python tools/v1_report.py run/validated/v1` 和 `python tools/v2_report.py run/validated/v2` 读取 `realtime` 指向的本轮平地基准，并复核两版各 190 个高度工况。
- 去除前 10 秒，观察进程 RSS 的首尾 20 点均值，差为 +13.646 MiB。编译 `tests/sample_size.cpp` 核实一条 TimeSample 和一条 InputLog::Entry 都是 48 字节。按物理计时、键盘输入、显示帧间隔记录，预计增加 13.739 MiB。显存第一个样本 1,246 MiB，其余 150 点均为 1,359 MiB。下一项做同一条轨迹的等长只读回放，量化无在线控制和输入记录时的 RSS。
- `python3 run/validated/interrupt-check.py` 在写完 4 条核对记录后发送 SIGTERM，程序保存状态并返回 130，改用另一可执行文件被拒，原文件加 `--resume` 恢复余下 12 局，16/16 无遗漏或重复。再次尝试续做完成的目录被拒。`python3 tools/road_repeat.py run/terrain/release --out run/validated/road-replay --bin ./build-proof/traybot --jobs 16 --ram` 从新目录重做 4,502 局。`run/validated/verification-tools.sha256` 记录本次复验工具与程序版本。


### 同轨内存对照和最终复现

- `GUI=./build-proof-ui/traybot bash tools/display-test.sh run/validated/display run/validated/soak run/validated/device/samples.csv` 对上述 300 s 记录按 `--speed 1` 做等长只读回放。平均 59.94 FPS，滑动一秒最低 40，常驻内存首尾均值差 +0.016 MiB。两次各 145 个稳定段整卡显存样本都为 1,359 MiB。在线常驻内存增加与写入记录的量相符，未看到持续的额外增长。结论限于本机和本次时长，未实测锁屏或关闭显示器。对照数据、图表和计算口径见 `run/validated/display/memory/report.md`。
- `python3 tools/road_repeat.py run/terrain/release --out run/validated/road-replay --bin ./build-proof/traybot --jobs 16 --ram` 新目录完整重跑 4,502/4,502 一致，含 917 次失败。附加批次 `run/terrain/phase` 在 `run/validated/phase-replay` 同样复现 448/448，含 80 次失败。两批共 83,401,959 个物理步、3,648,092 个 MPC 周期。逐局核对模型、输入、回放、光幕、事件、遥测和求解记录，只排除 `solve_us` 与 `turnaround_us` 两列机器耗时。原失败 997 次全部计入统计。两批分别保留 `summary.json` 和 `matches.csv`。
- `run/release/frozen.sha256` 固定正式控制和评分版本。`run/validated/verification-tools.sha256` 对应首次核对工具。后续为离线读写工具加入压缩读取和损坏识别，版本保存在 `run/validated/verified-tools`、`before-pack.sha256`、`after-pack.sha256`。没有调整控制、阈值、种子或评分窗口。用最终生成器复建 4,950 条计划命令全部相同。`run/validated/report-validation` 重新从原生回放复算，两批 12 个表格和图件逐字节一致。正式页曲线和评分相同，HTML 唯一差异是后来给附加组加了一个正式页不使用的菜单标签。附加页完全相同。详见 `run/validated/logs/report-comparison-final.log`、`report-comparison.log`、`film-proof.log`，11 个视频章节共 2,160 帧的时间线、曲线及字幕也复核一致。
- 离线校验执行 `PYTHONPATH=tools python3 tests/records.py -v` 通过 5/5。`.deps/dev/bin/ruff check --no-cache tools tests/records.py`、脚本语法和 Python 编译检查均通过。最终工具上执行 `python3 run/validated/interrupt-final.py` 再测 4+12 局中断恢复，拒绝换程序续算和重复续算。`python3 run/validated/check-archive-failure.py` 仅对拷贝截掉一个光幕压缩文件末尾 5 字节，准确拒绝该局并保留异常，其他 15 局一致，见 `run/validated/damaged-test`。`python3 tools/roads.py --bin ./build-proof/traybot --suite smoke --out run/validated/final-smoke --jobs 4` 两版各 8/8，见 `run/validated/logs/record-final.log`。

### 发布包与记录保存

- `bash tools/archive.sh TrayBot-C/run/validated/precheck.zip` 候选源码解到 `run/validated/unpacked`，复用现有 SDK，分别从空目录构建 `build-off` 和 `build-on`。无窗口 50/50、图形 51/51。`env -u DISPLAY -u WAYLAND_DISPLAY -u PYTHONPATH ./build-off/traybot road --controller mpc --terrain route --grade-deg 8 --out run/portable` 与正式 `route-10-both-v1.2-l6-g8` 回放逐字节一致。无窗口二进制也相同。图形模块嵌入了本机备用字体目录，统一 `TB_FONTS` 路径后目标文件一致。解压版 `./build-on/traybot demo --controller mpc --terrain route --grade-deg 8 --screenshot --out run/portable-gui` 在 RTX 5080 上 59.93 FPS，最低滑动秒 57，RTF 0.999996，记录与无窗口一致。见 `run/validated/logs/package-build.log`、`path-check.log`、`package-gui.log`。
- `python3 tools/evidence.py ../TrayBot-V1-V2-Evidence.zip` 生成证据包，含 5,115 个文件和入口 `打开报告.html`。解压后用 Chromium 检查 9 个页面、桌面及手机宽度、视频跳转、逐局数值和失败展示。用干净构建从包内回放重新积分两版 8° 连续路线与 3 m/s 左轮撞 10 mm 直角台，成功与碰框共 4 局 44,245 个物理步一致，见 `run/validated/logs/evidence.log`。证据包保留所有局的指标及上述 4 局的原生复现输入，其余原始记录保留在工程 `run/`。
- 只对本次生成的 `telemetry.csv` 和 `ir.csv` 做无损存储。附加组 896 个文件从 11,597,151,758 字节变为 3,297,143,734 字节。`python3 tools/traces.py run/terrain/release/{limits,sharp,approach} run/terrain/pilot6/limits run/terrain/sharp1/sharp --compress --jobs 6` 涉及 9,184 条路径、5,792 个文件，原 66,632,047,167 字节，压缩后 21,417,364,879 字节。已逐字节校对解压内容，保留相同记录的硬链接关系。再次预览剩余 0 条。二进制原生回放不变。`sha256sum -c --quiet run/setup/baseline.sha256` 确认只读基线未变。`run/` 当前约 301 GiB，WSL 内部可用约 482 GiB，宿主 E 盘剩余约 46 GiB。虚拟磁盘文件不会随这些操作立即缩小，未对宿主做压缩、关机或改设置。
- 压缩后附加组 `python3 tools/road_repeat.py run/terrain/phase --out run/validated/phase-packed --bin ./build-proof/traybot --jobs 16 --ram` 再次 448/448 一致。正式批次在 `run/validated/release-packed` 复测。

### 极限工况的横向偏移排查

- 对照同条件的两版原始记录发现，附加组 `step-10-left-v2.2-l0.24-grid-0-x-600` 在 5.077 s 入台、5.343 s 离开，V2 小球 5.561 s 偏心 131.94 mm，首次球距超限 5.480 s。6.626 s 已开始稳定回到半径 15 mm 内，之后仍有约 3° 航向残差。13.0 s 球距仅约 3 mm，车身横向偏移已达 1.312 m。左轮越过路面边缘，13.334 s 底部触地。相同输入 V1 也超过球距和速度门槛，16 s 跑满，横向最大偏移 0.866 m。原始证据 `run/terrain/phase/phase/{v1,v2}/step-10-left-v2.2-l0.24-grid-0-x-600`。
- `PYTHONPATH=tools python run/course/lab/offline.py` 从原轨迹核对越界时刻，197 个触地或越界记录见 `run/course/first-boundary.csv`。原两批共 100 次触发地图边界判据，全部为横向，94 次已经过完障碍。182 次底部触地中 85 次在轮心越过实际路面侧边缘之后，另 97 次发生在地图内。附加组 V2 的全部 10 次触地均先越界。保留原地图宽度、判定、打分窗口和所有失败。
- `run/course/anchor.sha256` 记录已发布实现。用 `python3 run/course/lab/build.py` 在独立目录做变量对照，完整使用原生场景与执行器，实际积分工作目录用 `/dev/shm`，留每局摘要、参数和异常附近逐帧记录。`python3 run/course/lab/compare.py` 检查 12 局原始实验二进制回放哈希一致。只用陀螺、俯仰横滚估计与当前指令恢复冲击后的航向，`run/course/pilot1` 中 P1 将越界 6 次降为 0，触地从 5 降为 0，碰框 2 次不变，均仍有超限。扩展对照初次读取通过局缺失的首异常字段报错，`run/course/pilot2` 留存，改为允许该可选字段缺省，在 `pilot2b` 从头重做。

- `python3 tools/road_repeat.py run/terrain/release --out run/validated/release-packed --bin ./build-proof/traybot --jobs 16 --ram` 退出 0。压缩后正式 4,502 局再次复现，含 917 次原失败。`python3 run/validated/compare-pack.py` 比对两批压缩前后统计 JSON 逐字节相同，逐局核对 4,950 个唯一键、通过判定、哈希、步数、MPC 周期及复验结果均一致。见 `run/validated/logs/compare-pack.log`。
- `python3 run/course/lab/p2.py` 覆盖原 100 次越界、59 次横移较大的直线通过和 16 次有横滚的转向通过。实际模拟 525 局。仅航向闭环使 100 次越界减为 17 次，再加入估计横向位移后降为 13 次。原 75 次通过不变，余下仍有球位和跟踪失败，见 `run/course/pilot2b/compare.csv`。

### 基于冲击轨迹的恢复控制候选

- 固定已验收抗冲击版到 `run/course/anchor.zip`，原冻结文件集在 `run/course/original`，执行 `(cd run/course/original && sha256sum -c --quiet frozen.sha256)`。原 `adaptive` 和更早的 `standard` 都保留原路径。控制器共享的候选改动只在 `recovery` 下触发，进入状态和退出状态在 `events.csv` 以 `recovery_mask` 记录，低三位依次代表航向恢复、保护减速、快速横滚补偿。无地图输入，所有轮端和盘端请求仍经过原公共限幅。
- `python3 run/course/lab/p3.py` 选 49 局曾越界的条件，限偏航纠正速率至标称 0.60 rad/s，保留冲击期原单轮分配，横滚恢复后才接入。仅用航向误差已把越界从 49 降为 6，与额外估计横向位移相同，因此去掉横向积分。6 局余下都是 0.6 m/s 左右单轮顶住 40 mm 凸台后出现近 90° 非指令转向，机器人向侧面冲出。`p4.py` 和 `p5.py` 复核 30、40 mm 凸台的 16 个失败条件。偏角达到 0.2 rad 就减速时，越界虽清零但碰框从 4 增为 6。0.5 rad 组无越界，碰框 4 局不变，原 16 局仍未过评分。自动减速走原有整形和限幅，名义参考及评分不动。
- `python3 run/course/lab/roll1.py` 对 26 局试验横滚前馈与反馈。只补横滚角会使平均峰值从 97.74 mm 增至 102.32 mm。`roll2.py` 试验冲击后约 300 ms 内增大受限目标速率的前馈，并用陀螺横滚速率修正托盘法向。`p6.py` 90 局，原 65 局通过，联合补偿中 `slide` 组为 71 局通过，但 V2 在 1.6 m/s 的凸台峰值有增大。`p7.py` 保留真实估速大于 1.6 m/s 的瞬态补偿，70 局高速对照从 45 局通过增至 51 局，球距峰值均值从 88.70 mm 降到 81.71 mm。以上在 `run/course/` 各 `pilot*` 和 `roll*` 子目录，实际参数与逐局指标在 `options.json` 和 `compare.csv`。这些均为开发样本。
- `python3 run/course/lab/p8.py` 用含全部历史越界样本的 709 个条件，航向单项与航向加托盘联合对照各跑一遍。原通过 433、提前终止 188、越界 100。仅航向恢复为 433、102、0，联合补偿为 470、100、0。原通过未丢，8 局从碰框变成倾角超限，仍保留为失败。新旧局时长不同时不直接比较全局 RMS。`run/course/steering/proof.py` 和 `run/course/steering/` 保存单独航向修正的二进制及四个原生复积分实例，V2 的 2.2 m/s 附加左轮对照横移 1.343 m 降至 0.570 m，偏心峰值仍超过 100 mm。
- `cmake -S . -B build-course -G Ninja -DCMAKE_BUILD_TYPE=Release -DTRAYBOT_GUI=OFF` 后编译。`ctest --test-dir build-course -R 'Recovery|FastRoll|CorrectHeading' --output-on-failure` 通过 5/5，含 3 m/s 左轮过 40 mm 深坑两版零在线堆分配测试。`PYTHONPATH=tools python3 tests/records.py -v` 6/6，原 4,950 个命令逐个校对相同，另在 `run/course/transfer-plan.json` 固定种子 3600～3671 的未测条件，留到参数冻结后做两步长对照。`python3 run/course/lab/native.py native1` 实测新控制在原两批的全量表现，程序与源文件留在 `run/course/lab/native1`。
- 新增临时落盘工具 `run/course/lab/batch.py`。首次试验发现经典控制没有求解摘要字段，改为核验其求解记录只有表头，并继续核对 V2 的摘要。用原始与压缩两类输入进行 3 组 16 局自测，均通过。新运行逐个积分，字节相同的自产文件可用硬链接，新的遥测和光幕文件无损压缩后逐字节复核。`tools/recovery_report.py` 用其中两组小样本验证，另核对旧基准报告与 11 个视频章节保持一致。

### 全量对照发现的退步与修正

- 首个原生候选 `python3 run/course/lab/native.py native1` 跑完原 4,950 局，1,521 局轨迹变化。`run/course/native1/compare.csv` 通过 3,953 → 4,047，新增 101，丢失 7。跑满 4,313 → 4,425，触地 182 → 97，碰框 290 → 230，倾角超限 165 → 198。原 100 个地图越界全部解除，另 1 个极限样本先前碰框，现越界。退步包括 V2 的 `resolution/step-10-left-v2-early`，速度 MAE 0.100747 m/s 大于 0.10。这一版不能作为发布默认。`python3 run/course/lab/regress.py` 实际复跑 14 局，逐一核对回放摘要一致，完整失败轨迹保留在 `run/course/regress`。
- V2 的 `approach/pit-20-right-v3-l0.24-grid-2201-dt0.5` 跨坑后 564、594、596～602 号外环周期触发短暂保护。连续时间的刹停估计在离散周期内反复跨过 3 m/s 目标，11 s 仍有约 −2.08e−5 m/s² 的微小变化率，未能释放保护整形器，导致后续正常制动被重复整形。对 `recovery` 采用分段常值速率的离散求和反解，保持原速度、加速度、加加速度约束。`ctest --test-dir build-course -R 'DiscreteStop|ShortSafety' --output-on-failure` 两项回归通过。同种子和步长下末秒平均速度误差 0.064806 → 0.001928 m/s，门槛 0.05。证据 `run/course/wheel-native/current/approach/v2/pit-20-right-v3-l0.24-grid-2201-dt0.5`。
- `python3 run/course/lab/w0.py` 验证 46 个条件的原生程序与单变量试验默认参数回放逐项相同。`w0.py`、`w1.py`、`w2.py` 各试验 552、828、400 局，`high.py`、`alignment.py` 各 468、240 局。增大单轮差动分配或提前减慢空转轮会把部分碰框改为倾角终止，也可能增大速度偏差。在 16 局排查样本中，仅将快速冲击时的横滚速率过渡范围从 0.4 扩展到 0.75 rad/s 就恢复所有原通过，尚需扩大样本验证。详见 `run/course/{wheel0,wheel1,wheel2,high,align}/compare.csv`。

- `python3 run/course/lab/w3.py` 对原生复现后的 619 个开发条件重测 3 组，共 1,857 局。原 346 局通过，43 局越界。快速冲击下将横滚速率过渡范围改为 0.75 rad/s 后，`soft` 保留所有原通过，新增 78，越界 0。增大差动请求的 `stiff` 有 439 局通过，但 V1 右轮 1.8 m/s 直角凸台种子 2201 半步长的速度 MAE 达 0.100067，未通过。原始对照在 `run/course/wheel3/compare.csv`。
- `python3 run/course/lab/land2.py` 检查失载时降轮速、回落时额外压盘与按航向误差调差动。用 `python3 run/course/lab/dir1.py` 对 32 个条件各测 19 组，按估计车速调节差动优于只按航向偏角触发。`python3 run/course/lab/dir2.py` 在 619 条件上对比估速与指令调节。估速组通过 441，未丢原通过，跑满 542，原先和现在都跑满的条件下球距峰值均值 74.22 → 61.60 mm，RMS 均值 14.16 → 13.30 mm。V2 右轮 2.8 m/s 撞直角台种子 2202 半步长的一局越界并碰框。下一轮 `python3 run/course/lab/dir3.py` 缩小高速差动分配上限，并检查全量中受影响的条件。
- `PYTHONPATH=tools python run/course/lab/test-report.py` 用人工构造的判定检查新尺寸报告的两步长配对、缺步、重复和条件不一致，未运行保留测试。计划摘要 SHA-256 为 `2df79ab25877697d6a315ea98eacb6c8989dade347b1da4b1ad2653679883bcd`。`PYTHONPATH=tools python3 tests/records.py -v` 6/6，另对 16 对小批实录试生成网页并确认控制方式、图像引用正确。`tools/evidence.py` 在未生成新批次网页时仍选中与原证据包相同的 5,115 个路径。

### 恢复策略冻结与干净构建

- `python3 run/course/lab/dir3.py` 覆盖原生候选更改轨迹的 1,521 局。高速差动请求分配的增量上限 1.3 N·m 时，保住原 877 个通过，另有 106 局转好，跑满 1,117 → 1,253。仍有一局 V2 右轮 2.6 m/s 过 10 mm 直角台（种子 2201）越界。`dir4.py` 在 72 个困难工况下试验纠偏等待时间、增益和分配上限。`python3 run/course/lab/check3.py` 核验 72 个候选与原生版本回放相同。正式控制代码回归含提前上台速度、2.6 m/s 凹槽球距、误差与保护释放、零堆分配等 8 项全部通过。在 `run/course/default-road` 用无显示的默认命令跑 16 局，`run/course/default-repeat` 全部重新积分一致，共 256,000 步。
- `dir5.py` 对比 851 个条件，分配增量上限 1.6 N·m 时，航向反馈增益从 2.8 提到 4.0 s⁻¹ 消除剩余越界，但 V2 右轮以 2.2 m/s 过 20 mm 凹坑的峰值从 97.20 增至 103.60 mm。`drifts.py` 复跑六局核对哈希并留存完整事件。在 `dir6.py` 中用 21 个边界样本对照六组，取航向时间尺度为 80 ms 接入时间的四倍，即 0.32 s，对应 3.125 s⁻¹。此组 21 局均跑满、无越界，严格评分仅 7 局通过。上述凹坑峰值 99.17 mm，仍接近 100 mm 上限。所有参数、摘要和异常附近数据在 `run/course/dir3` 至 `dir6`。
- 固定默认 `recovery`。横滚快速补偿期间，差动请求分配上限在估速 1.85 m/s 以上按每 m/s 增加 4 N·m，最多增加 1.6 N·m。仅影响两轮请求混合，实际扭矩仍严格执行原连续 4 N·m 及速度包络。保留 `--stabilization adaptive` 和 `standard`。`run/course/controller.sha256` 清单 SHA-256 为 `6383141ce78b9e3bf2a1de400eea5ccc767e0fe56894348bbc0f9b6cf0bfc95f`，包含控制代码、试验计划、装配和验证工具。`sha256sum -c --quiet run/setup/baseline.sha256` 与历史冻结清单均通过。`reference/smoke.cpp`、机械测试 6/6、记录测试 6/6 和格式检查见 `run/course/logs/preflight.log`。
- `bash run/course/lab/clean.sh build-recovery -DTRAYBOT_GUI=OFF` 干净 Release 构建，58/58。`bash run/course/lab/clean.sh build-recovery-core -DTRAYBOT_CORE_ONLY=ON` 独立控制核心 9/9。无窗口二进制 SHA-256 为 `97cf859be7eab8e4cbbc17e68ea39d2a1cc9998d59ccb972ed93d93480fea02b`。下一步并行运行 `bash run/course/lab/collect.sh recovery-phase recovery` 和 `bash run/course/lab/flat-check.sh v1 v2`，前者全局逐点重跑，后者核验 `tools/acceptance.sh`、`tools/mpc-acceptance.sh` 与历史平地批次。

- `bash run/course/lab/clean.sh build-recovery-ui -DTRAYBOT_GUI=ON` 干净图形构建 59/59，二进制 SHA-256 为 `f315835ef0b92b07853ee11fd3db5c397e2fda3b3d78cf498f375a735c87f8ab`。`bash run/course/lab/sanitize.sh` 采用 Clang 18、ASan 和 UBSan，在 `build-recovery-sanitized` 排除单独拦截分配器的六项测试，52/52。另对左右轮中的左轮 3 m/s、40 mm 深坑两版 1 ms 与 0.5 ms 各跑并重新积分，V1 峰值 77.948 / 78.013 mm，V2 为 81.451 / 63.092 mm。四局都过原门槛，时步影响明显。见 `run/course/sanitize`。
- `bash run/course/lab/flat-check.sh v1 v2` 26 和 25 条命令退出状态全部符合预期，更新后平地轨迹在 `run/validated/recovery-v{1,2}/tests`。M3 标称 V1 的 RMS / 峰值 3.312 / 8.778 mm，速度与偏航 MAE 0.00346 m/s 和 0.00540 rad/s。V2 为 2.784 / 8.695 mm、0.00328 m/s 和 0.00567 rad/s。M4 两步长两版均 20/20，十个设计组合的扫高记录相同。V1 的 281 份回放中 280 份不变，V2 的 279 份中 278 份不变。两处区别都是低速纯前馈对照在开始保护整形后有差异，峰值只差约 0.000005 mm，均在 10.118 s 碰框，无判定翻转。见各目录 `matches.csv`、`comparison.json`。`python tools/curves.py run/validated/recovery-v{1,2}/tests` 生成 560 张图。`PYTHONPATH=tools python3 run/course/lab/store-flat.py --store` 核对后将本批 1,674 个新生成的重复文件与已验证的同内容文件共用数据块，逐项校验，等效少占 14,923,858,830 字节，路径及原始数据保留。
- `python tools/road_report.py run/terrain/recovery-phase` 复算全部 7,168,000 步。`python tools/recovery_report.py --pair run/terrain/phase run/terrain/recovery-phase --out run/course/report-phase` 对比位置组，V1 182 → 190/224，V2 186 → 187/224。原先通过的没有退步，全部 448 局都跑满且无越界，另 71 局跟踪或球距超限。共同窗口下 V1 平均球距峰值 43.44 → 35.71 mm，V2 47.28 → 44.16 mm。V2 处在 15 mm 内的时间占比从约 94.7% 到 94.4%，存在改进空间。以 `step-10-left-v2.2-l0.24-grid-0-x-600` 为例，5.5 s 处偏心明显减少，6.2 s 左右车身回摆时再次偏离。另建 `run/course/lab/axis1.py` 在已知开发工况中做俯仰轴单变量对照，保留上述固定版本和未用过的复验条件。

### 4,950 局第一次恢复控制全量实测

- `bash run/course/lab/collect.sh recovery-phase recovery` 保持原模型、初始条件、扰动及指令，按每局原始工况实跑。`python tools/road_report.py run/terrain/recovery` 核算 4,502 局、77,547,930 步，含位置组共 84,715,930 步。`python tools/road_impact.py run/terrain/recovery --phase run/terrain/recovery-phase --jobs 5 --out run/validated/contact-recovery` 复核 708 份过障记录，48 份重合记录相符。`python3 run/course/lab/sums.py recovery release` 见 `run/course/logs/sums-official.log`。V1 和 V2 常规与交叉测试各 567/567，单独制动与绕行均 30/30。连贯路面扫速 58/64 和 59/64。1.2 m/s 连贯路面各 16/16。常规 60 局每局球距 RMS 的均值为 3.973 / 3.343 mm，最坏峰值 25.279 / 26.198 mm，与改动前相同。
- `python tools/recovery_report.py --pair run/terrain/release run/terrain/recovery --pair run/terrain/phase run/terrain/recovery-phase --out run/course/report-main` 新旧配对。主组 V1 1791 → 1850/2251、V2 1794 → 1837/2251。共同运行时间内平均峰值 47.75 → 42.80 / 47.26 → 42.77 mm，平均 RMS 9.593 → 9.027 / 9.008 → 8.518 mm。但 V2 15 mm 内占比 95.71% → 95.58%。加上位置组，共 3953 → 4064/4950，无通过转失败。越界 100 → 0，跑满 4313 → 4451，机身触地 182 → 97，碰框 290 → 211，倾角超限 165 → 191（包括 26 次由碰框转为倾角超限）。尚有 886 次未达标。V1、V2 以 3 m/s 左轮过 40 mm 凹坑的峰值分别 109.01 → 77.95 / 110.89 → 81.45 mm。以 3 m/s 左轮碰 10 mm 直角凸台，单轮失载 547 / 578 ms，依然在 6.148 / 6.179 s 碰框。
- 下一步 `TRAYBOT_RUNNERS=13 bash run/course/lab/confirm.sh recovery-phase recovery` 无窗口独立重新积分全部成功和失败。用 `python3 run/course/lab/axis3.py` 在已知工况中对比碰撞后短时俯仰加速度补偿。复验集在确定最终参数之前不跑。


### 直接检查过障段，补偿高速侧倾后的俯仰回摆

- `TRAYBOT_RUNNERS=13 bash run/course/lab/confirm.sh recovery-phase recovery` 成功。4,950 / 4,950 重新积分逐帧一致，含全部 886 次失败，共 84,715,930 步、3,710,029 次 MPC 周期。见 `run/validated/recovery{,-phase}-replay`。首轮恢复控制封存于 `run/course/first`，包含原清单以及 `recovery-snapshot.zip`，压缩包 SHA-256 为 `44a33d9278c347e25ceec46d8f6b496145ca87f65ecb91203c25e6c0e7e163fc`。初版控制、只读离线基线和首轮恢复清单重新核对无差异。
- `PYTHONPATH=tools python run/course/lab/recheck.py run/terrain/recovery run/course/report-crossing` 按步末时间复算 4,502 局球距，额外验证每局从进入到驶离后 0.5 s（含两端）的 RMS 和峰值。1.2 m/s 常规 30 局这段时间的 15 mm 内占比 94.7% / 96.2%，16 条连续坡道为 70.4% / 89.6%，60 种单轮入射为 72.2% / 85.3%。改进空间集中在物理过障段。`tools/road_report.py` 增加这张表和各局 5、10、15、30 mm 占比，原有完整评分不变。`PYTHONPATH=tools python tests/reports.py -v` 步长、边界、提前停止、无到达与坏记录校验 4/4。
- `python3 run/course/lab/axis{1,2}.py`（分别运行）先对 34 个已知工况检查额外的角速率和支点加速度项。基准轨迹全部与首轮原生二进制相符。无条件增强俯仰会使部分横槽偏心增大，改用冲击时侧倾角峰值作为权重。`axis3.py` 的 324 局中，0.05 至 0.08 rad 渐增至 0.8 增益可新增 25 局通过，但 V2 一处 1.8 m/s 轻微超出 0.1 m/s 速度门槛。采用更温和的增益继续，未采用退步版本。
- `python3 run/course/lab/axis4.py` 对首轮全部 1,255 局触发快速横滚补偿的记录重算。0.05～0.08 rad 渐增至 0.5 的方案，原 796 局通过全部保住，新增 30 局通过，轨迹改变 658 局。`axis5.py` 再比较 658 局，采用 0.05～0.10 rad 渐增至 0.8，两版再增合计 32 局通过、无通过转失败或越界。434 局双方均跑满时，平均峰值、RMS 分别降低 6.76、1.97 mm，15 mm 内占比增加 0.63 个百分点。增量作用于已有 55 ms 滤波、裁剪到 ±1.3 m/s² 的支点加速度，在横滚快速响应结束后再保持 700 ms。反馈只用已到达的传感和当前估计，`events.csv` 的 `recovery_mask` 新增位 8。下一条 `bash run/course/delivery/clean.sh build-ramp -DTRAYBOT_GUI=OFF`，随后核验候选和实际二进制。


### 标称速度的过障反馈与附加载荷对照

- `python3 run/course/lab/axis6.py` 用干净无窗口构建 `build-ramp/traybot` 核验 658 局，实际轨迹与选定回摆补偿逐帧相同。V2 右轮 2.2 m/s 撞 10 mm 高度场凸台球距峰值 105.29 → 86.56 mm，车速 MAE 0.0984 m/s，通过。同速左轮提前 600 mm，V2 球距 108.54 → 81.71 mm，但车速 MAE 0.1867 m/s，仍然失败。新增长时回摆复位、2.2 m/s 过台和两版无堆分配测试。`ctest --test-dir build-ramp -R AllocationFree --output-on-failure` 8/8。`run/course/ramp/source.sha256` 及同目录源码保留这个中间对照，二进制 SHA-256 为 `acd34c2c39d68eb2f3077b8a49591764358310a06b51ba945a6f7ada0edaa840`。
- `python run/course/lab/center.py` 分开检查 32 次过障的纵横球距和轮载。标称速度下，8° 上下坡连续 10 mm 颠簸，进入到离开后半秒的 X / Y 轴 RMS 为 V1 9.83 / 2.02 mm、V2 6.88 / 1.94 mm。`mild1.py`、`mild2.py` 改变负载响应时的角速度前馈、球位反馈带宽和支点补偿。只提高球位带宽到 4 rad/s，16 局 V1 都失败。`mild3.py` 的 293 个对照中，在已有负载响应期间增加 60% 参考俯仰速度，支点加速度增益从 0.20 降到 0.10，经典反馈频率从 2 调到 2.5 rad/s。0.8 与 1.2 m/s 的 32 局连续路面局部球距 RMS 降至 V1 10.45 mm、V2 7.48 mm。
- `python run/course/lab/mild4.py` 加上 1.2 至 1.6 m/s 之间平滑撤出增量的处理，2,020 局中新增 1 次通过，但 V1 额外 3～4 kg 有 5 次从通过变成碰框。故未采用无条件增益。`mild5.py`、`weight.py` 证实额外惯量会使加速段出现反向阻力估计，加载 3 kg 的平地转弯在 2.8 s 显示参考加速度 0.69 m/s²、等效阻力矩 −0.52 N·m，原配置同一时刻约 −0.02 N·m。单纯提高反馈频率在这些条件下有不稳定风险。`mild6.py` 比较八组保护方式，选用实际阻力估计与加速方向不符时回到基准增益直到复位，条件见 `docs/Roads.md`。不读取真实附加质量、坡度和试验标签。
- `python3 run/course/lab/load_sweep.py loads-native build-ramp/traybot build-check/traybot` 额外测 1.25 到 4 kg 每 0.25 kg 一档、平地转弯、8° 上下坡、连续颠簸。96 对中通过 81 → 82，无通过转失败。原生试验与前一轮候选 `run/course/weights/compare.csv` 文件完全相同，14 次失败仍然保留。`bash run/course/delivery/clean.sh build-check -DTRAYBOT_GUI=OFF` 64/64。两版低速和标称转弯、S 弯 M3 8/8，见 `run/course/quick-load`。初次复验误把含两种车速的父目录作为单局，改用各自的 `low`、`nominal` 子目录后全部通过。
- 计划清单 `run/course/delivery.sha256` 的 SHA-256 为 `4baa30ae4d4a4f7c8325d03f356660cb7cdf55ea0fe3ccf6919f36bc65b94df1`，预检和独立样例验证已补齐，未触碰原 `results/`。`tools/evidence.py --verify-samples` 用原先四份记录回归成功。下一步 `bash run/course/delivery/build-delivery.sh freeze off` 及 `bash run/course/delivery/build-delivery.sh core on sanitize`，完成后全量重新积分。新尺寸和速度复验条件的原始清单与 144 个输入逐项相符。


- `python run/course/lab/mild7.py` 用保护后的版本比较 2,354 局，覆盖常规、复合、极限、附加载荷与摩擦、高低立柱、两种积分步长及多档速度。相对首轮恢复新增 V1 / V2 各 13 / 11 次通过，原通过全部保住，未出现新越界或原先跑满改为提前结束。轨迹改变且双方都跑满的 1,443 局，平均球距峰值降低 2.885 mm，平均 RMS 降低 0.855 mm。并非每局偏心都下降，V1 14 局、V2 7 局局部峰值增加 3 mm 以上。详情 `run/course/logs/mild7-rank.log`。正式版本固定为 `run/course/delivery.sha256`，干净构建 `build-delivery/traybot` 的 SHA-256 为 `5075f8b0cc81202412be17d688c1f2d35ae150f32c7c39e892af403b357cf144`，64/64，和 `build-check/traybot` 相同。无窗口动态库检查无图形、Python 或缺失依赖。
- `TRAYBOT_RUNNERS=16 bash run/course/delivery/assemble.sh main` 已启动，按原计划重新跑位置组与主组。在获取额外复验数据之前固定上述源文件与二进制。接下来 `TRAYBOT_RUNNERS=6 bash run/course/delivery/assemble.sh transfer replay-transfer`，核验新尺寸、速度、误差与步长的泛化。不得把这批曾经试过的条件重新称为未使用过的条件，也不以该组结果选择参数。


### 发布验收、复验批次与交互报告

- 独立控制核心 9/9，含图形构建 65/65，无窗口 64/64。图形二进制 SHA-256 为 `90e587894ddb04498f0690ddd7a799fd39cd4b6c94fedc86fe8102512f8b89ee`。Clang 18 ASan + UBSan 56/56，分配拦截的 8 项在常规构建另测。另跑两版 3 m/s 左轮过 40 mm 凹坑、两种步长、逐局复验，见 `run/course/sanitize-final`。`bash run/course/delivery/current.sh` 中无窗口原目录构建通过，图形编译时进程收到终止信号 143，未见内存耗尽记录。`TB_COMPILE_JOBS=5 bash run/course/lab/current-retry.sh` 续编图形和独立核心，分别 65/65、9/9。`build/traybot` 与 `build-ui/traybot` 均已更新，逐字节等于本轮干净构建。
- `bash run/course/delivery/build-delivery.sh flat curves` 26 + 25 条验收命令退出状态符合预期，560 份轨迹及曲线，556 份回放和基准控制完全相同。两份低速前馈负对照仍在 10.118 s 碰框。V2 1030 mm 固定质量的 3 m/s 压力工况，重算增益时峰值 12.679 → 16.191 mm，沿用默认增益时 12.602 → 15.987 mm，速度与偏航评分不变且两次都通过。各组回放与证据位于 `run/validated/delivery-v{1,2}`，逐局差异保存在 `matches.csv`。两版高度扫描判定表未变。仅对本次新生成且字节一致的 1,668 个大文件复用原始盘块，共 14,855,042,897 字节。
- `bash run/course/delivery/post.sh delivery-phase` 核对 448 局、7,168,000 步。V1 197/224，V2 194/224；相对首版恢复 377 局、原控制 368 局均改善。没有越界或提前结束。57 局失败中，54 局只有速度误差超限、1 局只有球峰值超限、2 局二者均超限。1.6 m/s 及以下各位置和两种边缘均通过。`tools/road_dashboard.html` 为新版实测增加“看过障段”和局部各半径占比。首次跨书签切换时浏览器仅改变片段，已加同页事件。首次过障缩放光标可能落到全程峰值，改为寻找可见区段的球距峰值。`run/course/lab/check-cross3.py` 在 1500 与 390 像素宽度测试 8 对实录，两种视口均通过，见 `run/course/chart-test3`。
- `bash run/course/delivery/post.sh transfer-old transfer-new` 两批各 288 局分别核对 6,368,193 和 6,544,603 步。原控制 231/288，当前 239/288，新增 8 局通过，无原通过转失败，越界从 6 降至 0。1.2 和 1.5 m/s 各版各 24/24，1.75 m/s 在种子 3625 过右轮 12 mm 高台速度不合格，更高档有碰框和倾角超限。双步长同时通过 V1 59/72，V2 58/72。另有 V1 一组、V2 四组仅 0.5 ms 通过。不以这批复验结果调参。
- 可复核的原始冻结文件放在 `run/course/preregistered`，在该目录执行 `sha256sum -c --quiet run/course/logs/before-transfer.sha256` 与 `sha256sum -c --quiet run/course/delivery.sha256` 均通过，内含取得额外复验数据之前的二进制与源码。其后 GCC 提示 `tests/road.cpp` 的单行 `if` 套用 GoogleTest 断言宏可能涉及悬空 else。仅为该条断言补花括号，修改前后对照 `run/course/logs/receipt-update.diff`，脚本检查原清单和新清单只有该测试文件发生变化。无控制、模型、评分或条件变化。带花括号的发布清单 `run/course/delivery.sha256` 为 `1e1f494f50bc012720dcf5b2648270887edb394bc4ede6297421872de0333525`，运行中的仿真二进制与冻结件逐字节一致。下一步 `bash run/course/delivery/retest.sh` 重建测试并核对全部已用构建。


### 5,238 局恢复控制与极限工况汇总

- `bash run/course/delivery/retest.sh` 复测通过。两套无窗口 64/64、两套图形 65/65、独立控制核心 9/9，Clang ASan + UBSan 56/56。原生程序与冻结件一致。`bash tools/archive.sh TrayBot-C/run/course/precheck.zip` 后，`TB_COMPILE_JOBS=3 bash run/course/lab/portable.sh portable run/course/precheck.zip` 在新目录、仅还原三个依赖下载包的条件下，完成机械和接口校核、编译、64/64、65/65 以及无窗口 V2 连续颠簸和复验。新构建嵌入的本地依赖路径不同，仿真记录逐字节相同。日志见 `run/course/logs/retest-all.log`、`portable*.log`。
- `bash run/course/delivery/post.sh delivery contact`、`bash run/course/delivery/post.sh compare sample`。1 ms 与 0.5 ms 保持相同传感、控制与执行节拍。读回正式 4,502 局、77,625,353 步核对，同参数的 2,354 份原试验逐帧一致。正式组 V1 1,858/2,251、V2 1,848/2,251，合计 3,706。另有位置组 391/448 和新条件组 239/288。V1 共 2,174/2,619，V2 共 2,162/2,619。恢复控制从 4,184 增加到 4,336 局通过，没有原通过转失败。越出路面 106 → 0。5,238 局包括故意重复的交叉条件，不能作为实车通过概率。见 `run/validated/recovery/changes.csv`，`run/course/logs/assess.log`。`run/validated/final-samples/matches.json` 中 36 局原生复验都一致，含 9 局原失败。
- 4,722 局跑满 16 s，386 局未达到任务要求。提前结束 516 局，含 98 次车体触地、221 次碰框和 197 次倾角超限。正式组与位置组中原触地 182 → 98，原碰框 290 → 201，倾角超限 165 → 192，有 28 局由碰框转为倾角超限。仍然是失败。3 m/s 左轮撞 10 mm 直角凸台时，最长失载 535 / 555 ms，于 6.136 / 6.156 s 碰框。3 m/s 左轮过 40 mm 凹坑两版则通过，球距峰值 77.95 / 81.45 mm。1.2 m/s 每 2° 一档，上 26°、下 24° 通过，再陡一档均底部触地。实测触地、碰框和超出稳球或跟踪门槛均如实保留。
- 两版各 567/567 常规与交叉复验。常规 60 局的 RMS 等权均值 3.712 / 3.215 mm，最坏峰值 25.763 / 26.241 mm。1.2 m/s 坡道和颠簸 16 局两版全过，整局 RMS 均值 7.798 / 4.994 mm，过障段 9.81 / 7.12 mm，过障段 15 mm 内时间占比均值 87.2% / 93.3%。V2 在部分场景峰值略高。`run/validated/contact-delivery` 核对 708 局原始接触、速度和时刻。常规组 72/120 的球盘接触超过原非冲击选型假设 2 N，最大 22.76 N。全部压力档最高 78.27 N。轮端达 4 N·m，未启用短时峰值。实物仍需复核强度及接触参数。
- `PYTHONPATH=tools python run/course/lab/endurance.py` 用记录指令预演 120 s 平地驾驶，两版分别 120,000 步，实际仿真与无窗口复验一致。32 次指令变化含前进、倒车、左右转圈、连续变向和停车。V1 RMS 3.727 mm、峰值 9.092 mm，V2 RMS 2.504 mm、峰值 8.733 mm，见 `run/course/endurance`。这是指令预演。后续 `python tools/drive_endurance.py run/validated/endurance` 用真实窗口输入与实际到达时刻测量。实体手柄按用户意见暂不测。
- 本轮正式组重新积分时任务在 1,737 条完整回执后退出，日志无错误内容，内核未发现 OOM 或段错误。按原程序、计划、源数据摘要和校验器继续，命令 `python3 tools/road_repeat.py run/terrain/delivery --out run/validated/delivery-replay --bin ./build-delivery/traybot --jobs 14 --ram --resume`。另以同一程序复核原控制。待无窗口批量复验完成后，`bash run/course/delivery/gpu.sh bench deadline clock memory report` 复测真实窗口。


### 全部路测重新积分和往返驾驶预演

- 原控制用 `TRAYBOT_RUNNERS=9 bash run/course/delivery/post.sh legacy`。当前正式组续做正常结束，最初 1,737 局与续做部分合并后 4,502 份逐局回执全部匹配。`run/validated/legacy-release`、`legacy-phase`、`transfer-old-replay` 分别是 4,502 / 448 / 288 局，合计 89,770,152 个物理步和 3,859,806 个 MPC 周期，含原失败 1,054 局。`run/validated/delivery-replay`、`delivery-phase-replay`、`transfer-new-replay` 分别是 4,502 / 448 / 288 局，合计 91,337,956 步和 3,932,077 个 MPC 周期，含当前失败 902 局。六批使用同一个干净构建的二进制，共 10,476/10,476 局，181,108,108 步一致，7,791,883 个预测周期只剔除两项机器用时。完整表见 `docs/Validation.md`。验收前机械基线和发布源清单再次检查通过。
- `PYTHONPATH=tools python run/course/lab/pilot-return.py`。在相同动力学库上额外跑 8° 上坡、下坡各 39 s，坡中与坡外都停车，并原路倒车。连续路线 30 s，8° 上下坡加 10 mm 连续障碍。分别按 1.2 m/s 与 −1.2 m/s 给指令，不反馈车轮真值，不改测量、模型或策略。六局均完整返回，216,000 个物理步与无窗口复验一致。连续路线返程左、右轮到指定坑心的最近水平距离最差 16.17 mm，坡上及平地各次停车最后一秒平均绝对车速最差 0.00956 m/s。见 `run/course/return` 和 `run/course/logs/pilot-return.log`。此为记录指令预演，另用 `python tools/drive_return.py run/validated/round-trip` 对真实窗口做独立复核。
- 新增 `tests/driving.py` 四项输入和测量回归。`PYTHONPATH=tools python tests/driving.py -v` 通过。`tools/evidence.py --verify-drives` 用于复核 8 份现场驾驶输入。手柄未纳入，所有补测与 M3 和 5,238 局计数分开。等待 GPU 批次后，下一条命令 `bash run/course/delivery/motion.sh window endurance moving round-trip`。


### GPU 峰值冲击、时间回拨与横滚保护

- `bash run/course/delivery/gpu.sh bench deadline clock memory report` 已完成前三项。`run/validated/bench-recovery` 对两版分别在平地、8° 坡道连续颠簸、3 m/s 左轮过 40 mm 凹坑测试。RTX 5080、WSLg D3D12、私有 Mesa 25.2.8，1440×900。每个条件每种模式预热后五次，30 局实时窗口平均 60.04～60.05 FPS，最低滑动秒 59，实时倍率 0.999995～0.999996，均与不限速记录逐帧相同，日志与快照队列无丢失。不限速的平地计算倍率 V1 / V2 为 103.82 / 58.53，坡道为 9.81 / 9.14，过坑为 9.54 / 8.73。
- 15 局实时 V2 的 24,000 份逐周期结果用 `tools/road_repeat.py` 中 `same_plan` 核对，均与对应无窗口记录一致。采用 23,920 次，超时、无效和无解均为零。过坑时每局 8 次缺测或保护含首拍 1 次，另外 7 次触发保护。每局 3 次 stale 均为保护后重新提交时上一拍没有请求，发生在 5.680、5.770 和 6.180 s。无窗口和五次窗口一致。`run/validated/delivery-v2/deadline` 强制预算 1 µs 的对照中 1,598 次全部超时，经典回退峰值 8.778 mm、RMS 3.312 mm，16,000 步复验全同。
- 两个测试进程内分别用 `build-delivery/libclock_step.so` 回拨墙钟 3 s。`run/validated/clock-recovery` 坡道实测平均 59.93、最低 57 FPS，RTF 0.999995。`run/validated/clock-recovery-pit` 高速左轮过坑平均 59.95、最低 57 FPS，RTF 0.999996。两局的仿真轨迹与相同输入不回拨时逐字节相同，重新积分也一致。没有修改主机设置。
- 额外核对普通路测中的短时回退。V2 1.2 m/s 右轮过 10 mm 凸台，5.58、5.59 和 5.60 s 光幕两轴有效，横滚关节实测速率超过 2 rad/s，保护暂停预测。5.61 s 重提、5.62 s 采用新解。见 `docs/MPC.md` 和 `run/course/guard-pilot/guard.csv`。新增 `tools/road_mpc.py`，`PYTHONPATH=tools python3 tests/forecast.py -v` 四项通过。无窗口完整审计命令 `python3 tools/road_mpc.py run/terrain/delivery run/terrain/delivery-phase run/terrain/transfer-new --out run/validated/forecast --jobs 4` 计划在窗口实时率实测后运行。
- 新增 `tools/center_lookup.py` 和 `tools/center_lookup.html`，读取速度组 1,200、复合坡道 128、极限组去除平地 1,136 局，共 2,464 局。更改期望球距只影响可视标记。`run/validated/center.html` 在最终打包时与实测 CSV 逐格核验。当前尚在完成真实显示与内存长测。


### 窗口长测与连续操作

- `bash run/course/delivery/gpu.sh bench deadline clock memory report` 全部退出 0。`run/validated/display-recovery/memory/report.md` 对比相同轨迹连续各 300 秒。V2 零移动输入实际窗口在线 18,015 帧，平均 60.00、最低 59 FPS。回放 17,985 帧，平均 59.95、最低 43 FPS。预热后常驻内存首尾均值变化 +13.641 / +0.020 MiB。按相同编译参数的类型尺寸估计计时、输入和显示日志分别增加 13.739 / 0.128 MiB。稳定段整卡显存在线 1,338～1,339 MiB，回放 1,339 MiB。本机时长内未发现额外的持续增长，其他 Mesa 版本、显示器断电、Windows 锁屏、睡眠和驱动重置仍未测。
- `bash run/course/delivery/flat-reports.sh` 与 `python run/course/delivery/check_center.py run run/course/center-qa` 通过。两版平地各 190/190 高度组合和五次窗口复验。第一版球距图八类工况在 5 / 30 / 100 mm 半径下与源 CSV 逐格核对。1.2 m/s 单轮速度组最坏整局峰值都约 28.8 mm，均出现在种子 2202 的第 2 ms。新加过障时段切换，同时给出整局峰值、峰值时刻和过障峰值。仅改变浏览与分析，没有更改任何原始判定。
- `bash run/course/delivery/motion.sh window endurance moving round-trip` 按顺序运行。先测按键、暂停、单步、截图和 830 → 830 → 780 mm 重置。短驾驶 V1 / V2 最低滑动秒 55，五次积分复验一致，两次有意重置均保留失败判定。见 `run/validated/manual-recovery/summary.json`。
- 真窗口按键驾驶各 120 s，均 32 次指令变化。行驶 116.52 / 116.55 m，球距 RMS 3.738 / 2.548 mm，峰值 8.911 / 8.612 mm，5 mm 内时间 88.3% / 94.5%。均为平均 60.01 FPS、最低滑动秒 59、RTF 0.999999。原始按键为阶跃，包含切换的速度 MAE 0.10622 / 0.10777 m/s，命令保持至少 3 s 后为 0.00188 / 0.00230 m/s。末秒平均绝对车速 0.00061 / 0.00136 m/s。V2 共 11,998 次采用，首拍无观测、首次等待各 1 次。各自 120,000 步原生复验完全相同。证据 `run/validated/endurance`。跟踪按实际命令评估，不使用 M3 固定时间窗口为驾驶模式打分。下一步完成运动时内存对照和坡道往返，并对所有驾驶记录、V2 求解和视频核验。

### 坡道往返、窗口重建、控制器逐拍验证

- `bash run/course/delivery/motion.sh window endurance moving round-trip` 退出 0。`run/validated/moving/memory/report.md` 以实际两分钟 V2 驾驶轨迹在线 / 回放配对，包含 5,820 条非零输入。在线平均 60.01、最低 59 FPS，回放 59.86、最低 43 FPS。常驻内存均值增长 4.876 / 0.000 MiB，按记录量预期 4.922 / 0.046 MiB。两次稳定段的整卡显存均为 1,334 MiB。运动时也未观察到额外持续增长。
- `run/validated/round-trip/report.md` 保留 6 局真实窗口记录，8° 上坡和下坡各版均在去程和返程的恒坡段停车并再起步。每局 39 s、进退各一次。坡中各次停车末秒平均绝对车速最差 0.00304 m/s，纵向位置波动最差 1.17 mm。全程球距 RMS / 峰值，上坡 V1 5.070 / 21.166、V2 3.475 / 11.243 mm，下坡 V1 5.116 / 20.619、V2 3.616 / 11.724 mm。
- 另按正负 1.2 m/s 控制前进和倒车，30 s 内两次驶过 8° 上下坡叠加 10 mm 连续颠簸。V1 球距 RMS / 峰值 7.266 / 35.569 mm，V2 为 5.430 / 25.211 mm。按各自真实到达时刻独立核验每轮到对应凹坑中心的最近水平距离，最差 23.7 mm，要求 ≤100 mm。六局均未倒地、碰框或复位。平均 60.02 FPS、最低滑动秒 59，RTF 0.999997～0.999998。最终轮轴中点距出发点最远 48.7 mm。`bash run/course/delivery/motion.sh verify-drives` 两分钟驾驶与往返 8 局共 456,000 步、22,800 个预测周期均通过，见 `run/validated/drive-samples/matches.json`。
- `python3 tools/road_mpc.py run/terrain/delivery run/terrain/delivery-phase run/terrain/transfer-new --out run/validated/forecast --jobs 4` 通过。恢复控制的 2,619 局 V2 中，3,932,077 拍采用预测 3,907,784，等待 2,619，缺测或保护 19,809，过期 1,865。无效和无解均为零。3,383 拍尚未收到首个有效观测，16,278 拍是观测有效但触发保护，148 拍两者同时发生。每次无请求都逐拍核对限幅保护和传感有效位。所有过期状态都发生在上一拍没有提交、本拍恢复的时刻。`run/validated/forecast/guard.csv` 与早先单局导出结果逐字节一致。同步求解的时间统计与图形实时模式分开。
- `python run/course/delivery/check_center.py run run/course/center-qa-final` 浏览器验证通过。对 2,464 条正式记录对照两个显示时段、3 个半径、8 类路况。检查滚动与手机、桌面视口。视频用 `bash run/course/delivery/movies.sh pair v1 v2 impact` 及 `bash run/course/delivery/motion.sh return-video drive-video` 从本轮轨迹导出。下一步以 `bash tools/archive.sh TrayBot-C/run/course/prepack.zip` 建立源码候选，在独立目录重新构建并检查。


## 2026-12-20 07:17 CST　交付复验

V1、V2 平地 M0～M5 和本轮扩展路测的可执行项已完成。两版各 567/567 项常规与交叉验证通过。从证据包的六份逐局表重新配对，原来通过的 4,184 局全部保留，新增 152 局通过。启用冲击恢复的 5,238 局中通过 4,336 局，V1 为 2,174/2,619，V2 为 2,162/2,619。统计含刻意重复的诊断项。失败的 902 局包括 98 局车身触地、221 局碰框、197 局倾角提前终止、386 局跑到结束但至少一项门槛未满足。所有失败均保留。复核见 `run/course/lab/audit-shipment.py` 与 `run/course/logs/audit-shipment.log`。

- 首次在新目录生成首页时，链接检查误把稍后生成的 `recovery/report.html` 当成缺失文件。首错见 `run/course/logs/overview-first-failure.log`。只修改了 `tools/overview.py`，已知报告目标检查其 Markdown 来源，其他链接仍要求目标存在。使用 `/usr/bin/python3 tools/overview.py` 生成 23 个报告页与 1 个球距查询页。从两压缩包中排除这 24 个网页，在 `run/course/blank-render` 重建并逐个核对，内容完全一致。前后源码清单仅此脚本的散列变化。无动力学、采样、增益、评分与试验配置变更。
- `bash tools/archive.sh TrayBot-C/run/course/prepack2.zip`、`python3 run/course/delivery/distribution.py run/course/prepack2.zip`、`TB_COMPILE_JOBS=5 bash run/course/delivery/portable.sh distribution2 run/course/prepack2.zip` 在新目录完成。只复用依赖下载档。离线预检、接口自测、十种组合与 780 mm 校核均通过。无窗口 64/64、图形 65/65，空环境无窗口运行和原生回放与已测的 V2 坡道轨迹一致。见 `run/course/logs/distribution2*.log`。`run/validated/recovery/frozen.sha256` 覆盖包内除本交接记录外的 121 个文件，含外层项目约定。
- 独立用 ffprobe 检查并用 ffmpeg 完整解码六段 H.264 实录，全部为 30 FPS。双版对照与恢复前后为 1080p，分别 72 秒和 31.5 秒。两段原界面路线各 16 秒，往返 30 秒、连续驾驶 120 秒，均为 1440 × 900。见 `run/course/logs/check-clips.log`。离线浏览器从单独解压的 `打开报告.html` 正常跳转、打开视频与球距页。`python run/course/delivery/browser.py run/course/evidence-only/TrayBot-C/run run/course/browser-final` 通过桌面、手机、4 个分章播放器与 6 组交互曲线检查，见 `run/course/logs/browser-final.log`。
- `python3 tools/evidence.py ../TrayBot-V1-V2-Final-Evidence.zip` 写入 11,999 项。解压到 `run/course/distribution2` 后，在其 `TrayBot-C` 中执行三份清单的 `sha256sum -c --quiet`，再执行 `python3 tools/evidence.py --verify-samples run/rechecked` 与 `python3 tools/evidence.py --verify-drives run/driving-rechecked`。36 局路测共 529,755 步，含原判失败 9 局，8 局驾驶共 456,000 步，全部逐帧复现。两份 `matches.json` 与包内原件逐字节一致。见 `run/course/logs/copy-recheck.log`。整套路测逐步复验见前文。精简包提供每局指标，完整原始轨迹保留在实验机。
- 在该独立构建里运行 `./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8 --out run/packaged-demo`。默认 830 mm、固定立柱质量、种子 0、1.2 m/s、8° 上下坡与 10 mm 连续颠簸通过。球距 RMS 4.886 mm，峰值 26.311 mm。RTX 5080、D3D12、私有 Mesa 25.2.8，60.044 FPS，最低滑动秒 59 FPS，最长帧间隔 20.33 ms，实时率 0.999996。`replay.bin` 与独立无窗口结果逐字节一致。见 `run/course/distribution2/TrayBot-C/run/packaged-demo/{graphics,metrics}.json`。
- 2,568 份早期调试轨迹无损压缩，逐份核对解压内容与校验值，节省 20,273,289,421 字节。清单在 `run/course/diagnostics-compression.csv`。含新解压复验目录，`du -sh run` 约 405 GiB。只读 `results/` 与原始基线散列一致。
- 结论限于本机仿真。建议从 V2、1.2 m/s 开始。急剧单轮撞击需要降低速度，3 m/s 左轮撞 10 mm 陡边凸台时两版均碰框。两版合计 120 局标称道路中有 72 局球盘接触峰值超过原 2 N 选型假设，实物定型前还需校核接触模型与结构承载。按用户安排暂缓实体手柄。未测实体车、真实锁屏、关显示器和主机休眠。时钟注入、窗口帧率和内存结果见前文。
- 交付源码 `../TrayBot-V1-V2-Roads.zip` 和证据 `../TrayBot-V1-V2-Final-Evidence.zip`。外层目录执行 `sha256sum -c TrayBot-V1-V2.sha256` 校验，打开 `打开报告.html` 查看。下一条复现命令可用 `./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8`。需要复查样本时可用 `python3 tools/evidence.py --verify-samples run/verify-road-copy`，输出使用未占用目录。

## 2026-12-20 10:02 CST　GitHub 归档、换机复验与磁盘清理

在外层 `TrayBot/` 初始化 Git，使用 `gh repo create chubbyk-uu/TrayBot --private --source=. --remote=origin` 建立私有仓库。`main` 是开发分支。原始输入、V1 平地版、V2 平地版分别在 `archive/rev-c`、`archive/v1-flat`、`archive/v2-flat`，全新克隆后按文件核对 32、82、92 项，内容一致。`v2.0.0` 为两版道路验收快照，122 个源码文件与交付包逐字节一致。Release 的源码、证据、校验清单回下载后通过 `sha256sum -c TrayBot-V1-V2.sha256`。原始输入 `TrayBot-RevC.zip` 在本机保留。

**复原验证。** 本轮使用同一 WSL2 主机上的独立克隆和隔离环境。没有第二台物理主机。未改控制器、仿真、基线或评分规则。

- `gh repo clone chubbyk-uu/TrayBot` 后在新目录执行 `bash restore.sh --gui --reports`。从上游重新下载并校验 MuJoCo、ImGui、ImPlot。禁用继承的 ROS、Python、图形及 SDK 环境变量，系统包已存在，apt 安装列表用模拟模式核对。原生无窗口 64/64、图形 65/65。无窗口程序动态链接清单不含图形库及 Python。
- 以 Python 3.12 新建 venv 并安装 `requirements-analysis.txt`。首次检查继承了宿主机的 ROS 模块路径。清除 `PYTHONPATH` 后依赖检查通过。机械测试 6/6、十组与 780 mm 校核、辅助脚本 24/24 通过。证据包共 11,999 个文件，离线重复恢复新写入 0 项。重建的 23 个报告页和球距查询页与归档相同。单独恢复的报告通过桌面和手机浏览器测试，仓库 15 份 Markdown 的 156 个本地链接在恢复后均有效。
- 在独立克隆的 `TrayBot-C/` 中执行 `python3 tools/reproduce.py verify all --jobs 16 --ram --out run/verification`。按 `reference/road-cases.tsv` 逐局重建模型与轨迹，验证模型和回放字节的 SHA-256、物理步数、结束原因、判定、球距 RMS 及峰值。10,476/10,476 一致，181,108,108 步，耗时 21 分 38 秒。包括原控制 1,054 次失败与恢复控制 902 次失败。`matches.tsv` 为 1,309,750 字节，SHA-256 为 `0fefb0e02829921208178da86ddf3aaff5bd53918620ebf9b2854e0e9aa7f654`，与索引中对应列再次比对相同。每局临时文件随复验结束释放。
- 用 `/usr/bin/python3 tools/wsl_mesa.py --root <新目录> --jobs 6` 从 Launchpad 恢复 Ubuntu 25.2.8 的源码与锁定依赖，应用 D3D12 补丁并在独立前缀构建。`TRAYBOT_MESA_PREFIX=<新目录>/install ./build-ui/traybot demo --controller mpc --terrain route --grade-deg 8 --out run/isolated-gpu` 使用新构建的 Gallium，RTX 5080 平均 60.045 FPS，最低滑动秒 59，实时率 0.999995，种子 0、830 mm、固定立柱质量，球距峰值 26.311 mm。回放与无窗口结果一致。保留原有共享私有 Mesa，不改系统 GL。

**磁盘结果。** 使用 `du -x -B1` 按已用块统计，硬链接不重复计数。外层工程由 405.70 GiB 降至约 1.05 GiB，减少约 404.65 GiB。清理前 `run/` 占 404.19 GiB，其中 `run/terrain/` 占 330.03 GiB。按文件类型另计，遥测 145.39 GiB、二进制回放 119.10 GiB、早期调参归档 107.26 GiB。

- 从 GitHub 回下载的证据包恢复约 950 MiB 报告、指标和复验样本。逐文件比对后替换本地实验输出。清理 31 个旧构建、8 项缓存、5 个本地交付副本、早期调参及重复轨迹。共享内存的 14 份中断复验临时文件已对照原模型和轨迹前段，另释放约 256 MiB。明细在本机外层 `logs/storage-20261220.tsv`。保留 `build`、`build-ui`、运行依赖、原始资料、只读基线和全部工况复原索引。
- 清理后重新构建并运行两套 CTest，仍为 64/64 和 65/65。`python3 tools/reproduce.py audit` 通过。`tools/evidence.py --verify-samples` 与 `--verify-drives` 再次逐帧匹配 36 局路测和 8 局驾驶，包括 9 局原失败。当前目录的原生 GUI 同一路线平均 60.044 FPS，最低 59，实时率 0.999996。
- WSL 文件系统内的空闲空间已恢复。Windows E 盘的动态 VHDX 仍约 626.73 GiB，宿主卷剩余约 46.02 GiB。压缩将中止目标发行版，本轮未主动关闭用户会话。离线压缩方法见 `docs/Restore.md`。
- 下一条小规模复现命令为 `python3 tools/reproduce.py run delivery/routes/v2/route-10-both-v1.2-l6-g8 --out run/my-route`。输出已存在时取新名字。

## 2026-12-20 手柄转向与加速档

手动驾驶专项。默认 `standard` 保持原参数。`drive --drive-profile sport` 读取 `traybot.json` 的 `sport_drive`，键盘和 SDL 共用。仿真倍率仍为 1。控制器在行进和制动时收小转向目标，按车体质量和惯量计算加速度余量，补偿转弯时托盘支点的向心、科里奥利和角加速度项。V2 同步更新预测模型。原有电机、接触、传感、失败条件和自动工况不变。

证据在本地 `run/pad-speed-GStrZUNJ/`。以下文件名相对该目录。真实原档记录为 `run/xbox-check-u4R34U88/drive/`，830 mm、固定质量、种子 0、V2。左摇杆已到顶，实测峰值 0.611 rad/s。原记录 30 秒时仍在运动。用无窗口程序对旧记录重新积分，30,000 帧无差异，见 `legacy.json`。

- `sweep/summary.csv` 中只提高速度和转向参数的 fast 组在相同摇杆操作下球偏移峰值 172.53 mm，max 组碰框。保留失败回放。加上速度相关的限转和支点补偿后，630 mm 组斜向急换向仍超出 10° 估算条件，见 `formal/summary.csv`。只收纵向加速度时等线密度 630 mm V1 仍达 10.85°，见 `final/summary.csv`。按纵向余量的平方收小横向加速度目标，保留原地转速。
- `confirmed/summary.csv` 为最终 300 组加速档和 12 组原档对照。通过原生 runCase 重算，积分 1 ms，无窗口同步求解。对比用原记录的死区后输入按新旧上限缩放，原时刻不变，追加 4 秒回中。V2 830 mm 原档与加速档的球 RMS 分别为 6.34、7.74 mm，峰值 25.39、29.74 mm，路程 10.07、14.65 m。独立阶跃测试从给指令计时，满杆原地一圈 10.893、3.411 秒，到各自 90% 转速耗时 0.634、0.442 秒。稳态直行 1.2、1.9 m/s。两轴同时满指令时测得稳态偏航约 0.60、1.00 rad/s。
- 加速档包括两控制器、两立柱模式、630/730/780/830/930/1030 mm 六个高度各六种操作，另有固定质量 630/830/1030 mm 种子 0～19、等线密度 630 mm 种子 0～9 随机换向。固定质量 830 mm 两控制器另测 4° 上下坡以及 10 mm 起伏、凸台、槽、坑、粗糙和混合路，16 组都覆盖目标路面。确定性组种子 0。所有加速档工况正常到时，无倒地、碰框、落球和丢记录。各组球 RMS 最大 19.26 mm、峰值最大 66.85 mm，最大倾角 9.86°，最后 1 秒绝对速度及偏航角速度最大 0.0332 m/s、0.0115 rad/s。对照值依次为 30 mm、100 mm、10° 和停车 0.05 m/s。自由驾驶单列，不能据此推断自动轨迹跟踪通过。
- 加速档超出原力矩估算的 1 rad/s 车体角速度等假设。实测四路最大力矩 4.00、4.00、1.125、1.195 N·m，轮电机在个别工况触及连续上限，单路最长累计饱和 0.106 秒出现在 V2 凸台。原摇杆记录重算未发生饱和。详见各组 JSON 的 over_budget_s、min_reserve_Nm 和 cost.saturation_s。
- 实体 Xbox 通过 WSL XInput 和 SDL2 接入。加速档新开 60 秒窗口的 3,603 次采样均为零，`xbox-sport/` 只证明静止运行。另用本地 `virtual-test.py` 创建进程内 SDL 虚拟手柄，将原档操作反算为摇杆轴量后按单调时钟送入，运行 `virtual-pad drive --controller mpc --input gamepad --drive-profile sport --duration-s 35`。V2 真实时间窗口行驶 14.63 m，球 RMS 7.63 mm、峰值 30.93 mm，末秒平均绝对速度 0.00159 m/s、偏航 0.00083 rad/s。RTX 5080 平均 60.02 FPS，滚动最低 59 FPS，RTF 0.999998，无丢帧或指令丢失，35,000 帧重新积分一致。证据在 `virtual-drive/`、`virtual-summary.txt` 和 `virtual-replay.json`。实体手柄的加速档操作手感仍待复核。
- 原生回归用 `cmake --build build --parallel` 和 `ctest --test-dir build --parallel 4 --output-on-failure`，对 build-ui 同样执行，65/65 和 66/66 通过。新增 Inputs.SportSpinCornerAndDisconnect。按 README 编译并运行接口自测通过。两控制器各用 `./build/traybot test --stage M3 --controller mpc --headless --out <新目录>` 和 classical 复测 low、nominal，均通过。短立柱限幅调整后，再次验证旧档重积分，四个自动工况复跑的回放摘要与调整前一致，见 `legacy-final.json` 和 `post-m3.log`。`python tools/reproduce.py audit` 核对 10,476 条历史归档计划及指标，并未重跑历史全量。保留原始失败与最终统计，部分大 CSV 使用 zstd 压缩。
- 从工程根目录复现本地专项可用 `a=run/pad-speed-GStrZUNJ`，然后 `bash "$a/link.sh" && python "$a/final.py" repeat`，需已有原档输入和 NumPy。仅使用代码仓库时可执行 `ctest --test-dir build -R Inputs.SportSpinCornerAndDisconnect --output-on-failure`。下一条实体手柄复测命令为 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e ./build-ui/traybot drive --controller mpc --input gamepad --drive-profile sport --duration-s 90`，最后 5 秒松杆。

### 2026-12-20 实体 Xbox 加速档复测

已完成 90 秒实体手柄操作。默认 830 mm 固定质量、种子 0、平地、V2。运行 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e ./build-ui/traybot drive --controller mpc --input gamepad --drive-profile sport --duration-s 90 --out run/xbox-sport-RQZOmLJn/drive`。以下证据相对 `run/xbox-sport-RQZOmLJn/`。

- 5,402 次采样中 5,051 次非零。路程 83.45 m，实测速度范围 −2.006 至 2.017 m/s，偏航角速度 −2.019 至 2.003 rad/s。球 RMS 12.28 mm、峰值 40.08 mm，最大倾角 9.21°，无碰框、落球、倒地、力矩饱和和指令丢失。RTX 5080 平均 60.01 FPS，滚动最低 59 FPS，RTF 0.999999。见 `summary.txt` 和 `drive/metrics.json`。
- 最后回中在 88.853 秒，90 秒到时仍有 1.151 m/s。原局重积分 90,000 帧完全相同，见 `replay.json`。另用 `python run/xbox-sport-RQZOmLJn/stop.py` 保留原输入和 MPC 截止事件，回中续算 4 秒，逐字节比对原 90,000 帧一致。90.943 秒起速度与偏航绝对值持续低于 0.05 m/s、0.05 rad/s，松杆至停稳 2.09 秒，末秒球最大偏移 2.41 mm。续算见 `stop.json` 与 `stop.csv`，单列于实测窗口之外。
- 下一条复现命令为 `./build/traybot replay --run run/xbox-sport-RQZOmLJn/drive --verify --headless --out run/xbox-sport-recheck`，输出目录需为新目录。

### 2026-12-20 手柄控制跟随相机

右摇杆调整相对车头的水平角和俯仰，LT 拉远，RT 拉近，R3 恢复默认跟随，Y 循环六个预设。左杆与相机同时采样，仅左杆生成驾驶指令。右杆圆形死区 15%，扳机 5%。渲染线程按单调时钟积分，平滑时间常数 45 ms，单次最大间隔 50 ms。暂停可调视角。相机不写入运动命令和物理回放，操作次数保存在 graphics.json 的 gamepad_camera。

- 本地证据为 `run/camera-UfC2GVbG/`。使用 `cmake --build build --parallel` 和 `ctest --test-dir build --parallel 5 --output-on-failure`，对 build-ui 同样执行。无窗口 65/65，图形 68/68。关闭 SDL 的 pad.cpp 编译通过。SDL 虚拟手柄验证驾驶独立、死区、方向、缩放、断连、R3 复位、Y 长按防连跳。独立检查 30、60、120 FPS 下满杆一秒回中后转角均为 135°，长帧限幅及视角边界通过。
- 实体 Xbox 用 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e ./build-ui/traybot drive --controller mpc --input gamepad --drive-profile sport --duration-s 90 --out run/camera-UfC2GVbG/drive`，830 mm 固定质量，平地，种子 0。水平与俯仰分别记录 828、577 帧，LT 和 RT 分别 71、40 帧，Y 切换 7 次。R3 无按下事件，实体复位尚未验证。RTX 5080 实时率 0.999999，平均 60.01 FPS、滚动最低 59 FPS，高于 30 FPS。见 `drive/graphics.json`。
- 行驶 55.42 m，球 RMS 11.16 mm，峰值 38.26 mm，最大倾角 9.25°，无碰框、落球、倒地、饱和和指令丢失。末秒平均绝对速度 0.00167 m/s、偏航角速度 0.00016 rad/s。见 `summary.txt` 与 `drive/metrics.json`。无窗口重积分 90,000 帧完全相同，见 `verified.json`。下一条复测命令为 `ctest --test-dir build-ui -R Gamepad --output-on-failure`。实体可按上面的命令改用新输出目录，调整后按下右杆确认复位。

### 2026-12-20 主分支使用与报告恢复

仓库首页、工程手册、运行方案和验收说明已补充手柄驾驶与镜头控制。Git 只提交源码、配置、测试和文档。前文 `run/pad-speed-*`、`run/xbox-*`、`run/camera-*` 是本机调试和实测目录，未加入历史证据包。主分支的报告下载改用 HTTPS 和 curl，沿用 `TrayBot-V1-V2.sha256` 校验，并保留 `--archive` 离线入口。

- `PYTHONPATH=tools python3 tests/restoration.py -v` 通过 6 项。用 `python3 tools/restore_reports.py --archive` 指定已校验的发布包，再次安装时补齐 0 项，未覆盖现有文件。`python3 tools/reproduce.py audit` 对齐 10,476 条记录。这是历史记录核对，不计作新增仿真。
- 复测 `ctest --test-dir build -R Inputs.SportSpinCornerAndDisconnect --output-on-failure` 与 `ctest --test-dir build-ui -R Gamepad --output-on-failure`，1/1 和 3/3 通过。日志位于 `run/camera-UfC2GVbG/`。从新检出目录复现整套构建和报告恢复的命令为 `bash restore.sh --apt --gui --reports`。

## V2.1 开发

### M0 基线与 M1 归因

冻结提交 `a09453a` 及本机 `run/v21/base-cli`、`freeze.sha256`。在项目根目录运行 `python tools/reproduce.py audit` 核对 10,476 条历史计划与指标，`python tools/reproduce.py run delivery/routes/v2/route-10-both-v1.2-l6-g8 --out run/v21/base-route` 重新积分一致。复核 V2 的三批 recovery 记录，保留原工况和阈值。2,619 局中 457 局失败，按终止原因或首个不可挽回的评分项分为碰框 104、倾角越界 102、触地 50、速度 145、球距峰值 54、偏航 1、未覆盖路段 1。109 局仅速度未过。明细在 `run/v21/failures.csv`。

用 `PYTHONPATH=tools python run/v21/samples.py` 复跑 6 组单轮撞台，逐帧摘要与历史一致，保留在 `run/v21/original/`。10 mm 左轮凸台、1.8 m/s、种子 2201、1 ms 时，约 5.25 s 双轮离地，5.36 s 右轮着地而左轮仍失载，车速随后降至 1.44 m/s 又升至 2.3 m/s，固定窗口 MAE 超过 0.1 m/s。下一步固定场景对照扰动、接地力矩分配及滤波。原始评分窗口和扭矩限制不变，无地形预知，不启动强化学习。

### M2 估计与预测、M3 冲击恢复候选

新增独立的 `--controller mpc21`，在光幕采样时刻融合托盘 IMU 的速度及位移增量。光幕失效与丢失门槛不变。转弯时在预测和执行中同时补偿托盘支点运动。按相同的驾驶输入做闭环对照，用 `drive --headless --inputs DIR --duration-s 90 --drive-profile sport` 重放指令。初版只融合 IMU 时，标称平地球距 RMS/峰值 2.55/7.74 mm，第一段 Xbox 加 4 秒停车为 10.43/30.41 mm，证据在 `run/v21/fused-m3`、`run/v21/fused`。

`bash run/v21/next/start b4` 等本机参数对照覆盖转弯、手柄、混合路与单轮撞台，见 a4～a8、b3～b6 的 CSV。旁路修改未进入交付。高速单轮冲击时直接加大轮端差速权重会牺牲速度，多组 2.6 m/s 仍碰框。候选采用托盘 39 rad/s、冲击横滚 32 rad/s、位置代价尺度 4.5 mm、纵向位移误差限幅 100 mm。估计到接近边缘或关节余量不足时，Sport 逐步收小手柄请求，仍保留原指令。用 `cmake --build build --parallel` 编译并冻结 `run/v21/rc`，启动 `python tools/v21.py --jobs 16 --tmp /dev/shm --exe run/v21/rc --out run/v21/all`。全部工况按旧模型摘要逐局核对，不以抽样替代通过率。

### M4 驾驶场、M5 显示和首轮回归

首轮候选 45,624,628 个积分步，2,182/2,619，通过数比 V2 多 20，新增 35、退步 15。常规 567/567，混合路 1.2 m/s 为 15/16，过障段平均 5.160 mm。12°、20 mm 路段偏航 MAE 0.1016 rad/s 超出 0.10。保留 `run/v21/all/cases.csv` 并继续对照。使用 `bash run/v21/flat.sh run/v21/flat run/v21/rc`，M2 5/5、M3 标称 1.634/5.488 mm、M4 20/20，压力与双模式扫高通过。90 秒两段手柄指令 6.10/18.34 和 5.65/20.32 mm。第一段末秒仍运动，不算停车。

`build/traybot drive --headless --duration-s 16 --inputs run/v21/up --controller mpc21 --terrain arena --spawn slope --out run/v21/hill`，车轴从约 110 mm 上升到 302 mm 后下降。其余车道执行 `python tools/arena.py --jobs 4 --tmp /dev/shm --out run/v21/lanes`，11/11 到时，混合道最大横移 1.30 m，不能声称每个单轮障碍都已命中。场地测试首次在单轮台的两轮之间取样，正确读到平地，修正了测试探针位置并加入另一侧保持平地的检查。构建 build-ui 并运行 CTest 70/70。用 `bash run/v21/gui.sh run/v21/gui` 验证 Tab 复位，原局记 reset，第二局从坡道起点重开，未获得窗口焦点，键盘缓停生效，不能算作驾驶。GPU 为 RTX 5080，11 秒平均 59.82 FPS，滚动最低 56 FPS。下一步检查新参数、驾驶和长时运行。

### M6 控制对照与二轮回归

- 保留第一轮的失败，`run/v21/next/b12.csv` 在相同 18 条组合路上比较 21 组。将受扰时偏航误差增益由 11 增至 14，单轮卸载时的差速折减系数从首轮 0.33 回调至 0.27，负载变化时附加俯仰参考速率由 0.6 增至 0.9 倍。以 50 ms 行程设置 90～125 mm 的纵向累计位置误差上限。正式程序在原 16 条 1.2 m/s 复合路全过，整局与过障段平均 RMS 为 3.216 与 4.772 mm。见 `run/v21/short2`。
- `python tools/v21.py --jobs 15 --tmp /dev/shm --exe run/v21/rc2 --out run/v21/all2`，原始清单、种子与步长，45,666,774 步，常规及交叉 567/567。总计 2,179/2,619，新增 29 局、退步 12 局，未达到 90%。失败主因按终止原因优先再按首个评分项，速度 134、碰框 105、倾角 104、倒地或车体触地 50、球距峰值 44、偏航 2、覆盖 1。通过原有评分线且过障 RMS 较低优先，放弃首轮多通过的 3 局净数优势。逐局表在 `reference/v21-road.tsv`，原 CLI 生成逻辑在 `tools/reproduce.py`。
- `MPC=mpc21 BIN=run/v21/release/traybot bash tools/mpc-acceptance.sh run/v21/complete` 干净目录 25 条命令通过。M2 5/5、M3 低速及标称全释放通过，标称 1.634 / 5.488 mm，速度和偏航 MAE 分别 0.00458 m/s、0.00540 rad/s，末秒 0.00126 m/s。M4 种子 0～19 两步长均 20/20，压力、测量扰动、双模式扫高及 6 次重积分通过。首轮日志与指标已精简，保留原始失败和必要复验入口。

### M6 自由驾驶与保护

- 用 `SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT=0x045e/0x028e build-ui/traybot drive --controller mpc21 --input gamepad --drive-profile sport --terrain arena --spawn slope --screenshot --duration-s 90 --out run/v21/xbox`。实际换区后第 8 局 `reset-7` 在 28.298 s 碰框，峰值 202.79 mm。用旧候选 `run/v21/rc2 replay --verify --run run/v21/xbox/reset-7 --out run/v21/hitverified` 保留实时求解时序，28,298 帧一致。只施加相同运动输入、同步求解时峰值 127.65 mm，不能当作同一碰撞。对照脚本 `run/v21/shock.sh`，指令 1.75、1.9 m/s 均在末组碰框，1.6 m/s 也有 127.44 mm 峰值。
- 增加 Sport 连续冲击和横坡保护。垂向比力偏离重力超过 4 g 或估计横滚超过 0.055 rad 后，按正常加速度和加加速度回到标准档上限，5 s 无再触发后用 2 s 恢复。输入不变，单列 guarded_s，不修改原自动评分。行驶时间相同可能少走十几米，另开延长指令组并核对实际轮迹。复测命令为 `python tools/arena.py --profile sport --speed 1.9 --traverse --out run/repeat-arena-21`。
- 使用同一实体 Xbox 命令，改为 `--spawn step --out run/v21/xbox2`。第二次凸台实驾 `reset-2` 行驶至 53.83 m，轮迹对中 12/15，RMS/峰值 7.30/38.98 mm，39.73 s 保护，RTF 1.000，平均 59.47 FPS、滚动最低 50 FPS，RTX 5080。结束为手动复位，单列失败。此轮在最终停车处理的起步隔离前运行。
- `python tools/standstill.py --out run/v21/still` 检查从静止释放及先行驶再停车。停稳后 20～30 s 俯仰峰峰值，1 ms 步长下 V1 0.0311°，V2 0.0555°，V2.1 原方案 0.1242°。0.5 ms 仍有 0.123°。按 `run/v21/idle/second.log` 对照，在手动驾驶回零后仅近平衡状态收小 MPC 运动增量和托盘修正，保留 LQR、负载补偿和保护。初步 0.0223°。后续将其限于曾收到驾驶请求的情形，避免改变起步前状态。物理模型仍无独立电机侧、齿隙、齿轮弹性及电流环，不能给出实机静态抖动结论。

### M6 电机响应和高速失效复核

- 第二轮实驾 `run/v21/xbox2/reset-3` 的 5 s 保护在凹槽末段失效，34.909 s 碰框，峰值 189.61 mm。保留与上一局一致的旧执行文件及 `run/v21/ui-replay-{2,3}/replay.json`。延长到 7 s 后，原手柄输入另加回零，凹槽只走到 44.29 m。改为显式 `--impact-guard` 后可单独比较，不计入默认控制成绩。原越界遗漏已修复，任一轮心出界立即判失败，`run/v21/pit-edge` 38.817 s 复现。另开一组在 35.6 s 松杆，保留越界局。
- 固定两轴力矩上限及速度降额，仿真层增加可选一阶转矩响应。用上一拍实际转矩在 1 kHz 电机时钟更新，零时间常数为原模型。单测覆盖复位、半步保持和左右轮隔离。指令 `build/traybot road --controller mpc21 --terrain step --side left --relief-mm 10 --target-mps 1.9 --gimbal-tau-ms 5 --out run/lag-example` 及回放重积分一致。
- `for s in 1 .5; do python tools/gimbal.py --exe run/v21/no-guard --jobs 9 --tmp /dev/shm --dt "$s" --out "run/v21/lag$s"; done`。830 mm、固定立柱、种子 0、左轮 10/15 mm 凸台和凹槽，1.2/1.9 m/s，时间常数 0、2、5、10、20 ms。两种步长各 35/40，全部覆盖目标，失败全为 1.9 m/s 左轮 15 mm 凸台碰框。1 ms 步长下该工况两轴最大跟踪误差由 5.45° 增至 6.36°，最大实发力矩在 1.91～2.18 N·m，云台请求未削顶。时间常数是假设值，未做电机实测辨识。
- 关闭额外驾驶保护的对照 `run/v21/adapt/base`。1.9 m/s 直行，凸台、凹槽均碰框。凸台最后一次单轮冲击中有悬空轮超速、再接地偏航放大、横滚与球横向速度反转。单独压制空转削弱反作用力矩，`run/v21/adapt/four.log` 中 18 组该类修正均未救回凸台。后续按相同指令和相同目标覆盖复测，另列未调参速度。

### M6 冲击恢复定版

- Sport 默认关闭额外降速。以 500 Hz 更新侧倾趋势、轮速可信度及垂向振动强度。失载且侧倾时降低速度误差的反馈权重，保留俯仰和角速率反馈。侧倾稳定后按短时积分的航向和侧偏恢复，驾驶者明确转向时撤掉侧偏项。持续强振动时提高托盘对车身横滚角速率的补偿系数。通过 `--impact-guard` 单独启用 7 s 保护，紧急失测和越界保护仍在。
- `python tools/arena.py --profile sport --speed 1.9 --out run/v21/result-sport --jobs 8 --tmp /dev/shm`，种子 0，1 ms。对照 `run/v21/adapt/base`，凸台及凹槽从碰框转为到时，实际 44 m 过障段均速 1.900 / 1.891 m/s，峰值 73.11 / 74.74 mm。轮迹对中 11/15、12/15，原有紧急保护 0.47 / 0.28 s，附加保护均 0 s。相对 V2 在凸台、凹槽和凹坑均多中目标，球距峰值也更大。半步长峰值 106.01 / 146.82 mm，不能按完整过障达标报告。实驾第一轮失败指令重新同步求解至 35 s，RMS / 峰值 16.84 / 95.77 mm，改变了轮迹及求解时序，仅为对照。
- `PYTHONPATH=tools python run/v21/rough-verify` 和 `PYTHONPATH=tools python run/v21/rough-long`。19 个碎石相位以 0、1、10、42、100、150、200、250、300、350、3、30、70、110、180、220、270、330、360 为种子。持续振动补偿使高速到时数从 5 变为 8，仍碰框 11 局，全部峰值超过 100 mm。标准档完整行驶 19/19，峰值达标 16/19。Sport 开保护并延长至 41.5 s 松杆可行驶至结束 19/19，峰值达标 17/19。报告包括失败和少走的里程。公共脚本以 `--spawn gravel --seed N` 选择同一工况。驾驶场 138 条明细在 `reference/v21-arena.tsv`，云台 80 条在 `reference/v21-gimbal.tsv`，正式程序复跑两步长与之前逐字节一致。

### M7 交付复测

- `cmake --build build --parallel`、`ctest --test-dir build --parallel 4 --output-on-failure` 73/73，桌面版和全新目录 `run/v21/fresh-build` 各 76/76。配置命令 `cmake -S . -B run/v21/fresh-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ROOT="$PWD/.deps/mujoco-4.2.0" -DTRAYBOT_GUI=ON -DBUILD_TESTING=ON`。日志 `run/v21/rebuild.log`。用新目录程序执行 `MPC=mpc21 BIN=run/v21/fresh-build/traybot bash tools/mpc-acceptance.sh run/v21/accept-final`，25 条验收命令全部符合预期，包括失败对照。运动接口自测和 V1/V2 各 3 局重新积分通过，见 `run/v21/previous-final`。
- 标称 M3 及 M4 结论保持。两次完整自动复测 `run/v21/all2/evidence.tsv`、`run/v21/final/evidence.tsv` 与 `reference/v21-road.tsv` 字节一致。调整手动驾驶及增加默认关闭的电机滞后后，`PYTHONPATH=tools python run/v21/strata` 分层复验 137 局、2,104,341 步，包含 29 局新增通过、12 局退步及全部 1.2 m/s 复合路线，逐帧摘要全部匹配。全量仍为 2,179/2,619，未达到 90%。复测入口 `python tools/v21.py --verify --jobs 8 --out run/repeat-roads21`。
- `bash run/v21/compare.sh build/traybot run/v21/real-input` 用两段完全相同的输入比较 V2 和 V2.1。第一段 90 s 球距 RMS 12.28 → 5.92 mm，在 10 mm 内的时间占比 57.54% → 90.73%。第二段 11.16 → 5.74 mm。第一段需要额外 4 s 确认停车，续算末秒 0.0014 m/s。`python tools/standstill.py --out run/v21/idle-final` 两步长停车俯仰峰峰值 0.02230° 和 0.02285°。电机齿隙、轴系弹性和硬件抖动未建模，未实测。
- `build-ui/traybot drive --controller mpc21 --terrain arena --spawn step --drive-profile sport --input keyboard --screenshot --duration-s 12 --out run/v21/window-final`。RTX 5080，平均 59.90 FPS、滚动最低 57，实时率 0.99999，3 类丢帧均 0，`run/v21/window-verify/replay.json` 一致。手柄实驾见 M6，定版后仅重施运动指令，未再手动驾驶。早期用 `LD_PRELOAD="$PWD/build-ui/libclock_step.so"` 注入系统时钟负跳变，16 s 实时率 0.999994，`run/v21/clock-replay/replay.json` 16,000 帧一致。
- 复现方法与边界见 `docs/V21.md`。当时 `run/v21/` 约 1.6 GiB。实驾原始记录与中间失效轨迹已在收尾时重新整理，见[本地归档](docs/Restore.md#v21-诊断与本地归档)。下一条高难度复现命令为 `python tools/arena.py --spawn gravel --profile sport --speed 1.9 --seed 1 --out run/repeat-gravel-1`，预期碰框。后续重点为连续强颠簸、单轮高速撞击与实物传动参数辨识。

## V2.1 续作 · 保持指令速度的冲击恢复

### 起点与试验约束

- 冻结 `d346e9a`、`run/goal90/baseline` 和初始 2,619 局清单 `run/goal90/v21-road.tsv`。原控制器通过 2,179 局，至少要有 2,358 局通过才达到 90%，需要净增 179 局。保持常规与交叉 567 局。全程保留原路况、轮胎、电机连续力矩及降额、种子、原始指令和评分窗口。附加限速关闭，不据地形、工况编号、种子或未来信号改变策略。不用缩短路程或减小参考速度来获得通过。
- `python tools/arena.py --spawn gravel --profile sport --speed 1.9 --seed 1 --out run/goal90/repeat-gravel-1` 复核上一版，碰框且轨迹摘要一致。原始 440 局失败含 202 局单轮凸台。2 m/s 单轮碰撞的典型原轨迹在 1.62～2.76 m/s 间摆动，俯仰及偏航恢复时互相占用轮端力矩。
- `python run/goal90/r.py`，从原命令重建 30 局，控制器按真实可得观测更新，完整积分的通过判定、速度误差、球距 RMS 与峰值和原表一致，见 `run/goal90/base.csv`。离线开发使用同一 MuJoCo 环境在冲击前复用相同前缀，筛掉早期发散的候选，仅完整重新积分可计入验收。开发记录 `h1.csv`、`h2.csv`、`l1.csv`、`weak.csv`、`roll1.csv`。短时提高俯仰和角速率反馈能减小低速过坎的速度误差，但对高速单侧失载并不充分。过早给支撑轮正力矩会增大偏航和侧倾。下一步按负载、振动和左右轮接触差异分别研究。
- 新增留出工况不参加调参。在最终冻结后，以种子 317、509、761、1013 组合 1.8、2.1、2.35、2.55 m/s 两侧单轮 10 mm 凸台与凹槽、积分 1 ms、宽 0.24 / 0.22 m、`--perturb --jitter-ms 3 --drop .05 --edge-error .05`、默认起点，另列 64 局结果，不合并进原分母。

### 轮端与云台的分工试验（开发阶段）

- 保留冲击首段与失败状态，见 `run/goal90/base/`、`run/goal90/gbase2/`。从车身 IMU、编码器到控制器均为原调度，首个高垂向比力与轮端接触时刻吻合。2.6 m/s、左侧 10 mm 凸台、种子 2201 可见偏航与侧倾同号，先两轮失载，再单轮接地。此时另一只轮接近空载转速，支撑轮同时负担俯仰与转向。2 m/s、双轮 30 mm 凹槽则出现大幅纵向失速，首个响应与凸台不同。
- 离线可行性实验 `python run/goal90/search2 a2-s2.4 s2.4`，按冲击后分段力矩搜索，完整复算记录在 `run/goal90/tr-a2-s2.4.csv`。原球距 157 mm，协调驱动可到 75.5 mm。序列只用于判断物理可行性，不用于控制或验收。相同方法在 2.6 m/s 未解决俯仰反冲。
- `python run/goal90/ph2` 用即时观测替代序列，单列去掉保护降速的对照。提前入障的 2 m/s 10 mm 单轮凸台，`phase2/pha2_p21.csv` 的速度平均误差 0.080 m/s、峰值约 77 mm。2.6 m/s 的 `phase2/s2.6_p11.csv` 反冲到 3.9 m/s 以上，仍失败。低速增益试验见 `low1.csv` 与 `low2.csv`，仅提高姿态反馈会影响持续爬坡。
- `python run/goal90/gopt gop1 g1.2-30,bg1.2-30 single 16 1560`，按失载、滚转与俯仰反馈调配两轮力矩。1.2 m/s、30 mm 单侧凹槽短时测试由碰框降至 48 mm，速度平均误差约 0.074 m/s。横跨 20 种冲击的拆分试验见 `run/goal90/gs.csv`。以上开发记录不计入通过率。下一步继续用原工况全长检查通过与退步，设计只依赖可用观测的统一切换律。开发脚本和大轨迹只留本地，交付以原生命令和逐局轨迹摘要为准。

### 泛化要求与留出清单

- 各冲击分别拟合的早期候选不能交付。完整开发子集 `python run/goal90/join.py` 在 1,188 局中从 855 局通过变为 851 局，新增 80、退回 84，详见 `run/goal90/join.csv`。过坑回升时的偏航、横滚信号与单轮撞台阶相似，连续路面误触发。保留 `run/goal90/seen/`、`run/goal90/filt0/` 作为回归证据。加入近期稳定性判断并区分下降与撞击的先后次序后，`python run/goal90/round2.py` 在 472 局短时筛选中仍有 5 局轻载或坡道退步。不得将短时筛选当作正式通过。
- 明确要求泛化。定版用有物理含义的少量共享反馈与连续风险量，不按工况名、种子、预设速度、几何高度、入障时间分配控制参数。观测、执行器、指令和评分器均保持原设置。
- `python tools/generalization.py --list` 冻结 544 局，指纹 `9097103b266d55965e058dd370890e0eda8185030f46882b22ecf99738210b3d`。包括前述 64 局和 480 局随机尺寸、车速、起点、高度、立柱、积分步长及传感扰动的独立测试。定版前不看盲测结果，绝不把它们加到 2,619 局中。调参只增加独立的 240 局开发样本，指纹 `d81673210f5120edee679db97ca301866eb0df39787818df435c5d6fa8ecf72f`。开发对照 `python tools/generalization.py --exe run/goal90/baseline --development --jobs 16 --tmp /dev/shm --out run/goal90/dev-v21`，原版 161/240，保留 `run/goal90/dev-v21/cases.csv`。

### 单轮离地判定（V2.1 开发）

- 以两只 IMU 的比力、角速度、云台编码器和已施加扭矩估计车轴合力与滚转力矩，分配成左右轮沿车体 Z 的承载。轮胎横向接触点未知，误差带按轮宽和轮距计算。独立用两个 1 ms 电机周期的已施加力矩积分减去车轮与转子角动量增量，除以 2 ms 得到地面反力矩。单轮承载低且几乎不传递反力矩才确认空转。两轮合力同时消失则直接判双轮卸载。控制器只读 Observation，接触几何和法向力只进入独立验收记录。
- `python tools/wheel_contact.py --jobs 14 --tmp /dev/shm --out run/goal90/edge1`，以原控制器、种子 58000～58107、双侧或左右各自 6/14/24 mm、0.8/1.45/2.15 m/s、0.5/1 ms、680/830/980 mm 建立 216 局，仿真 187 局越过整段，150 局满足原工况门槛。保留失败前可得的全部接触数据。逐物理步分别记接触几何分离与法向力低于 1 N，前后各 6 ms 内一对一配对起落事件，另列持续至少 8 ms 的子集。首次允许仅凭单轮极低承重判定，导致贴边轻载误判 605/2062 个采样点，下沿持续离地只匹配 275/358。
- 修正后重跑同一命令改用 `run/goal90/edge2`，仍未切换控制。几何分离在 IMU 采样点的精确率/召回率由 96.41%/99.25% 变为 98.42%/98.51%，物理步为 97.17%/97.82%，1～20 N 误报 85/2062。持续离地上、下沿分别配对 496/496、354/358，着地 476/477、358/358。包含短弹跳时离地为 501/503、489/503，另有多报 40、44 次。不是实机准确率。双 IMU 和转速仍按仿真设定，齿隙、扭矩误差、量化与带宽都会影响判定。两次原始命令、摘要、事件在各目录的 cases.csv、summary.json、events.csv。编译与 5 项单测见 `run/goal90/b16.log`。下一步用同样的离地监测复查闭环控制及独立工况。

### 原清单与留出工况冻结复测

- 用户要求先完成测试再评估 90% 是否可达，算法需要泛化。记录当前试验候选，不用盲测结果重新选参数。固定的开发试验仍为 C++ MPC 外环，增加轮端接触估计以及短时力矩与云台反馈。未改动任何道路、评分器、动力学、限幅或驾驶指令。原有安全恢复开关保持不变，自动路测不启用可选驾驶保护。
- 观察到坑底着地与撞击对侧上沿的速度变化可相反。限空转幅度的统一方案在浅槽有所改善，却使 30 mm 单侧深槽重新碰框，见 `run/goal90/land1.csv`。按落地后偏航和俯仰修正的试验见 `run/goal90/land2.csv`、`run/goal90/t20a.csv` 和 `run/goal90/t20b.csv`。这些是局部筛选，不能用来声称全长通过。
- 侧向上、下沿的真实闭环加了左右轮与采样保持回归，`ctest --test-dir build --output-on-failure -R 'SynchronizedSupport|SupportTest'` 6/6，日志 `run/goal90/r19.log`。下一步按冻结参数从零时刻复算，每局单独进程，核对临时试验程序与含正常日志的命令行程序。开发程序哈希清单 `run/goal90/freeze.sha256`。原版 `d346e9a`，冻结版本用 `python tools/v21.py --exe run/goal90/frozen --out run/goal90/native20 --jobs 13 --tmp /dev/shm`，盲测用 `python tools/generalization.py` 对原版与候选分别复算并校验模型一致性。正式可复现命令与结论待本轮试验完成。

### 逐轮离地复核完成，冻结的联动候选未采纳

- 2026-12-20，本轮按用户要求先测完、评估能否泛化达到 90%。原版 `d346e9a`，临时开发版本为 `run/goal90/frozen`。技术说明与复核入口见 [逐轮离地试验](docs/WheelContact.md)。仅将车轮承载、反力矩和离地判断保留在诊断链。未把这批联动力矩增益投入默认控制。没有放宽 35° 车身相对世界竖直的倾角门槛，也没有改变指令、限幅、地形、扰动、积分周期、评分或分母。
- `python run/goal90/vmain` 从零重算 2,619 局。另一次 `python tools/v21.py --exe run/goal90/frozen --out run/goal90/native20 --jobs 13 --tmp /dev/shm` 完成 46,270,018 个物理步。结束原因、通过判定、球距 RMS、峰值与速度误差逐局核对 0 个差异，见 `run/goal90/guard-report.log`。2179 → 2257，86.18%，新增 130、退步 52，离 2358 差 101。常规 567/567，标准混合路 16/16。所有 126 局新增通过的非平地道路入障速度逐局一致，另有 4 局平地推力。默认版对照与候选版按终止原因计碰框 105 → 40，倾角 104 → 119，车体触地 50 → 54。候选版倾角终止前有 82 局率先耗尽速度误差预算，12 局已超球距峰值，25 局先触发倾角。即使仅解决此前所有 52 局退步仍差 49 局，两版都未通过的 310 局中 133 局为单轮台阶。
- `python tools/generalization.py --tmp /dev/shm --jobs 9 --exe run/goal90/baseline --out run/goal90/hold-old`。用同一清单 `python tools/generalization.py --tmp /dev/shm --jobs 9 --exe run/goal90/frozen --baseline run/goal90/hold-old/cases.csv --out run/goal90/hold-new`。544 个模型和入障速度逐一相同。64 局同尺寸组 43 → 54。480 局随机组 316 → 319，18 得 15 失，按块重采样的净改善区间含 0。单轮台阶 34/80 → 31/80。没有根据留出结果选增益。今后该清单仅作回归，独立泛化需要新样本。
- `python run/goal90/guards`、`python run/goal90/full_ablation.py`、`python run/goal90/blind_ablation.py`。同时关掉原有紧急降速做离线对照，原清单有触发的两版分别从起点复跑 850 和 1,108 局，未触发局复用完全相同的轨迹。原版 2179，候选 2251，新增 129、退步 57。原先新增的 130 局有 125 局继续通过，另 5 局未通过。随机组 316 → 316，18 得 18 失。证据 `run/goal90/evidence/ablation20.csv` 和 `ablation-blind.csv`。无证据支持继续调这批增益可以稳定达到 90%。不能由这轮实验断言所有无前视控制器都不可能达标。
- `python tools/wheel_contact.py --varied --exe run/goal90/observer-only --out run/goal90/observer-extra --tmp /dev/shm --jobs 5`，另 96 局上、下沿，种子 63000～63095。几何离地精确率 98.61%、召回率 98.62%，上/下沿持续至少 8 ms 的离地分别匹配 229/229 和 159/160。按同样的命令换 `--exe run/goal90/frozen --out run/goal90/edge-extra --jobs 9`，98.68%、98.91%，整局通过 60 → 55。当前没有测实体编码器噪声、齿隙与实时扭矩辨识，不能将这些准确率外推实机。
- 默认保留诊断后 `python tools/v21.py --verify --exe run/goal90/observer-only --tmp /dev/shm --jobs 14 --out run/goal90/observer-v21`，45,666,774 步，仍为 2179/2619。`cmp reference/v21-road.tsv run/goal90/observer-v21/evidence.tsv` 完全相同。已执行 README 的 `reference/smoke.cpp` 自测、`python -m unittest -v test_design` 6 项、`python check_design.py --all --out run/goal90/preflight` 十组与 `python check_design.py --height-mm 780 --mode linear_density --out run/goal90/h780`。编译与 `ctest --test-dir build --parallel 4 --output-on-failure` 79/79、图形构建同测 82/82。`PYTHONPATH=tools python tests/contact_evaluation.py` 3/3。见 `run/goal90/testing.log`、`ui-check.log`、`contact-py.log`。本轮不涉及界面或手柄，未重开显示窗口。
- 独立开发快照复建用 `python run/goal90/frozen-study/rebuild.py --out run/goal90/rebuilt`，抽取 32 局模型和回放 SHA-256 核对一致，另用 `--group baseline-no-brake` 与 `--group candidate-no-brake` 重建后抽查共 22 局，判定、结束原因和球距峰值均一致。配对证据 `run/goal90/evidence/paired.tsv`，两组共 3,163 行，列 old 为原版，new 为候选。只在本地保留未采纳的试验快照 `run/goal90/contact-study.tar.gz`。开发中间数据已按文末记录精简，早期调参命令只作历史记录。下一条独立复核可用 `python tools/wheel_contact.py --varied --tmp /dev/shm --jobs 8 --out run/recheck-wheel-96`。
- 归档前复核 `PYTHONPATH=tools python -m unittest discover -v -s tests -p '*.py'` 共 27/27，初版和复核版的 216 局命令与轨迹摘要一一相同。归档 `run/goal90/contact-study.tar.gz` 约 924 KiB，SHA-256 为 `f3438b952ef08281b89c89705cddf54bed39e75a261ae062105d47105bbd3a49`，已用 `tar --compare` 和包内的逐文件摘要校验。正式程序继续以 `reference/v21-road.tsv` 作为原版复现依据。

### 2026-12-20 收尾与下次复测

- 本次结束开发。保留 V2.1 的逐轮诊断，联动候选仍未采纳。正式版 2,179/2,619，90% 至少需 2,358 局。未改限速、验收条件或原有力矩控制。下次如设计新策略，当前 544 局只能用作回归，需另外冻结独立工况。
- 运行 `cmake --build build --parallel` 和 `ctest --test-dir build --parallel 4 --output-on-failure`，无窗口 79/79。桌面构建 `cmake --build build-ui --parallel 4` 与 `ctest --test-dir build-ui --parallel 4 --output-on-failure` 82/82。收尾未改界面，未重新实驾或测帧率。以下检查日志在 `run/goal90/wrap/`。
- 从 Git 暂存区用 `git checkout-index --all` 导出独立临时目录，用本机 MuJoCo 4.2.0 SDK 按 README 从零构建 Release 无窗口程序。CTest 79/79、C++ 接口自测、机械校核 6/6、Python 测试 27/27 均通过。留出清单 544 局指纹一致。见 `clean-build.log`。
- 在该目录执行 `python tools/wheel_contact.py --tmp /dev/shm --jobs 12 --out run/contact-check` 和同一命令追加 `--varied`、改用 `--out run/contact-varied`。两组种子与前述 216 局、96 局相同。两份逐局表、两份事件表共 312 局和 8,915 行事件均与原记录逐字节一致。首次比对发现 216 局历史摘要缺少匹配容差 6,000 µs 与持续时间 8,000 µs 两个说明字段。原数据保留，Git 随附的两份 `reference/wheel-contact-*.json` 均已与干净构建的输出核对成功。见 `clean-drive.log`、`clean-compare.log`。
- 另跑 `python tools/v21.py --verify --tmp /dev/shm --jobs 3 --case delivery/nominal/v2/uphill-4-both-v0.6 --case delivery/limits/v2/pit-80-left-v2-l0.4 --case delivery/approach/v2/step-10-left-v2.8-l0.24-box-2202-dt1 --out run/three`，上坡通过，凹坑与凸台碰框，均与基线相同。见 `clean-road.tsv`。收尾未重复全量积分，已对前述 2,619 局的 `observer-v21/evidence.tsv` 再次执行 `cmp`。
- 按仓库根目录 `du -sB1 .` 实际分配空间，从约 3.85 GiB 降至 1.69 GiB，释放约 2.16 GiB。清理多次构建、临时筛选、重复回放和无须保留的逐帧数据。保留 `results/`、验收报告与样本、在用构建、依赖和实驾输入。历史大包 `dev-traces.tar.zst`、`development.tar.zst` 已由[精简归档](docs/Restore.md#v21-诊断与本地归档)取代，不再提供全部早期调参轨迹。
- 把 4 份本地归档实际解压至临时目录，核验文件摘要和归档内容，16 个实驾 `replay.bin` 均与各自的指标文件匹配。`sha256sum -c reference/baseline.sha256` 通过，`python tools/reproduce.py audit` 核对 V1、V2 共 10,476 局一致。见 `restore-check.log`。下一条复核命令为 `python tools/wheel_contact.py --varied --tmp /dev/shm --jobs 8 --out run/recheck-wheel-96 && cmp reference/wheel-contact-96.json run/recheck-wheel-96/summary.json`。

## V2.2 研究 · 越过 35° 后能否恢复

- 起点 `c39bd4e`。2026-12-20 按用户要求重新评估倾角门槛、离地与落地恢复。用 `python tools/wheel_contact.py --varied --tmp /dev/shm --jobs 8 --out run/v22-study/recheck-wheel-96` 复现，摘要与 Git 参考一致。增加仅限自动 road 的 `--observe-tilt` 诊断，继续真实物理积分到触地、碰框、落球或原时限，越界计入原始失败。保持原控制、动力学、原始速度和评分区间。
- 记 `b=run/v22-study`，`a=run/goal90`。原生编译和 CTest 79/79。用 `python "$a/frozen-study/rebuild.py" --out "$b/observed"` 重建未采纳的试验版。`python tools/tilt_study.py --paired "$a/evidence/paired.tsv" --side old --jobs 12 --tmp /dev/shm --out "$b/observe-old"`，另一组改为 `--side new --exe "$b/observed/build/traybot" --out "$b/observe-new"`。初次汇总发现 NumPy 整数无法序列化，已修复重跑，逐局表字节相同。
- 取原始清单和原留出清单中所有倾角终止局，种子见 `observe-{old,new}/cases.csv` 的命令列。295 次初始模型和越界前（含当步）回放 SHA-256 均与原始记录一致。原清单 V2.1 104 局中触地 55、碰框 33、落球 16。旧候选 119 局中触地 105、碰框 7、落球 7。越界到终止的中位时间 137 和 99 ms。另 34 和 38 局留出试验同样全部失败，无一回到 35° 内。不据此将 35° 视作普适物理上限。下一步在冲击首段对照轮速、俯仰和偏航反馈。

### 首轮反馈对照 · 2026-12-20

- 检索了受约束两轮倒立摆相平面与吸引域、防滑优先级、落地冲击不变控制、推车球盘观测与移动操作 MPC 文献，适用性和原始链接见 [冲击研究](docs/ImpactStudy.md)。开发比较用 `PYTHONPATH=tools python run/v22-study/dev/comparison.py`，原生同步仿真，26 局从零积分，初始版 8 局通过，强制离地轮速同步仅 3 局，增加俯仰与横滚联合补偿 12 局。扩大到 240 局开发集后联合补偿平均保护时长上升，未选用。开发阶段脚本只留本地，短时对照不作正式成绩。
- 冻结 `--impact-feedback` 方案 A。只给原轮端力矩加入按冲击、侧倾和意外偏航加权的俯仰相平面反馈，MPC 规划、限幅、正式评分与指导速度不变。冻结前 `python tools/generalization.py --validation-v22 --list` 指纹 `a0a7a12a76d0b498c765256ac18220e0a6f157d10feaa06f695b0434fb7d9578`，用 20261220 生成 40 组共 480 局。完整命令和种子保存在两份 `cases.csv`。代码指纹见 `run/v22-study/feedback-lock.sha256`。三局试跑及单轮撞台 `replay --verify` 一致。
- `python tools/generalization.py --validation-v22 --jobs 7 --tmp /dev/shm --out run/v22-study/validation-base`，候选加 `--exe run/v22-study/frozen --impact-feedback --baseline run/v22-study/validation-base/cases.csv`，并发 15，输出 `validation-feedback`。通过 306 → 322，增加 21，退步 5。入障速度 480/480 一致。两版共同通过的 301 局平均峰值从 29.82 升至 30.42 mm。全组碰框 34 → 36，触地 1 → 4，倾角终止 37 → 39。证据 `valid-result.json`。
- 用 `bash run/v22-study/build-abl.sh` 独立重建只在实验目录使用的无应急降速版本。分别执行 `python run/v22-study/ablate.py validation-base-off run/v22-study/validation-base 5` 和反馈组对应命令。曾触发的 161 和 163 局从零复算，其余沿用同一轨迹。两版取得 306、322，仍增 21 退 5。未向正式程序添加取消保护的开关。复跑全部退步局，见 `conflicts.log`。4 局来自上下坡，1 局来自混合路。此后 480 局转为回归数据，不能再用作修改版的盲测。

### 负载与球位加权 · 2026-12-20

- A 原清单用 `python tools/v21.py --exe run/v22-study/frozen --impact-feedback --tmp /dev/shm --jobs 15 --out run/v22-study/main-feedback`。基线取 `run/goal90/observer-v21/cases.csv`，已按 Git 原始清单核对命令、模型、回放与判定。配对 2,179 → 2,189，增 34 退 24。台阶净增 14，但上下坡合计净少 9 局。A 冻结时的源码与可执行文件校验见 `run/v22-study/study-a/files.sha256`。重建 26 局筛选用 `bash run/v22-study/repeat-lab.sh repeat2`，初次重建 `repeat/comparison.csv` 与原件逐字节相同。
- B 的 `--weighted-feedback` 在 A 上按原负载估计和球距外推值衰减，缺失任一轴估计时撤销附加力矩。参数、动机及参照文献在[研究报告](docs/ImpactStudy.md)。B 冻结前确定第二批指纹 `7ec2c68495dfa718293ff3c166f1b5faf3ffa0dd952ba517b597db69d496aa73`，种子 20261221。代码及程序摘要见 `run/v22-study/weighted-lock.sha256`。
- 仍记 `b=run/v22-study`。第二批基线 `python tools/generalization.py --exe "$b/frozen" --validation-v22 20261221 --jobs 13 --tmp /dev/shm --out "$b/val2-base"`，B 用 `python tools/generalization.py --exe "$b/weighted" --weighted-feedback --validation-v22 20261221 --baseline "$b/val2-base/cases.csv" --jobs 15 --tmp /dev/shm --out "$b/val2-weighted"`。入障速度 480 对一致，314 → 318，增 7 退 3，碰框 33 → 34。按 12 局成组重采样的通过率变化区间含零。复跑第一批改种子为 20261220，基线 `validation-base`，输出 `validation-weighted`，并发 6，306 → 315，增 9 退 0。5 个已知退步局均恢复，独立复跑摘要匹配。对照结果在 `blind-a.json`、`blind-b.json`、`regression-b.json`。
- 同步用 `bash "$b/build-abl.sh"` 与 `python "$b/ablate.py" val2-base-off "$b/val2-base" 5` 和 `python "$b/ablate.py" val2-weighted-off "$b/val2-weighted" 6`，各重算 161 和 155 局。第二批关闭应急降速后 314 → 319，增 7 退 2，碰框 32 → 35。证据 `valid2-off-result.json`。现有研究均未引入额外限速。
- `python tools/tilt_study.py --jobs 5 --tmp /dev/shm --out "$b/limits-old"` 及前述旧候选 `--side new` 的 `limits-new`，补测越界前 150 ms 的接触和执行器限幅。原版 92/104 局、旧候选 114/119 局整个窗口始终至少一侧轮端受限。原版最短 122 ms，云台只在 16/104 局触发限幅。对照见 `reference/tilt-study-104.json`。上坡反例种子 934901，A 在总倾角 20.35° 时驱动组件触地。关键片段在 `pair-297-{a,b,c}/window.npz`。触地是验收失败，未进一步试验其后能否重新站稳。

### 研究结论与复验交接 · 2026-12-20

- B 原清单执行 `python tools/v21.py --exe "$b/weighted" --weighted-feedback --tmp /dev/shm --jobs 13 --out "$b/main-weighted"`。用 `python tools/feedback_report.py run/goal90/observer-v21/cases.csv "$b/main-weighted/cases.csv" > "$b/main-b.json"` 配对 V2.1。2,179 → 2,190（83.62%），增 21 退 10，距 2,358 还差 168 局。碰框 105 → 108，触地 50 → 48，倾角终止 104 → 101。共同成功的 2,169 局球距 RMS 均值 4.65 → 4.73 mm。常规 567/567，但 1.2 m/s 混合路线由 16/16 降为 15/16。失分局 `delivery/routes/v2/route-20-both-v1.2-l6-g12` 偏航 MAE 0.10867 rad/s，门槛 0.10。原清单共 6 局球距超标、4 局跟踪超标导致退步。用 `PYTHONPATH=tools python "$b/regressions.py"` 重放原始 10 对和第二批独立样本 3 对退步，模型、回放和通过标志全部一致，证据在 `retreats/`。两项研究均未启用为默认值。
- 无窗口与 UI 目录分别用 `cmake --build build --parallel 4`、`cmake --build build-ui --parallel 5`，再分别用 `ctest --test-dir build --parallel 3 --output-on-failure` 和同参数的 `build-ui` 目录，82/82、85/85 通过。`PYTHONPATH=tools python -m unittest discover -v -s tests -p '*.py'` 32/32。用 `g++ -std=c++20 -Wall -Wextra -Werror -pedantic reference/smoke.cpp -o "$b/iface" && "$b/iface"` 核对接口。`sha256sum -c reference/baseline.sha256` 14 项一致。最终程序上用 `tools/v21.py --verify` 抽验上坡、凹坑及两种单轮台阶 4 局，另用 `build/traybot replay --verify` 检查继续积分、A、B 各一例，首个差异均为空。原版 2,619 局使用此前的完整记录核对，未在最终程序上全量重复积分原版。未测实机、实际手柄驾驶和新路面硬件。
- 五份主比较汇总与[参考摘要](reference/impact-pairs.tsv)一致，文档命令经 Bash 语法核对，错误组合与驾驶模式下的研究开关均被拒绝。证据见 `run/v22-study/final-*.log`、`replay-final.log` 和 `regressions.log`。本轮完整逐帧临时文件已压缩成保留首个违规、入障及终止前后的 `window.npz`，对照完整回放摘要后逐字段检查。重画[对照曲线](docs/impact-traces.png)与原图 SHA-256 一致。研究目录约 150 MiB，未改动只读基线。
- 下次先用 `d=$(mktemp -d run/tilt-check-XXXXXXXX) && python tools/tilt_study.py --tmp /dev/shm --jobs 8 --out "$d/check" >"$d/test.log" 2>&1 && cmp reference/tilt-study-104.json "$d/check/summary.json"`。两组反馈全量命令见[研究报告](docs/ImpactStudy.md)。建议先试受限的左右轮力矩分配，再验证轮、盘、球联合预测。两项尚未实施，未据局部成绩改变 35°、跟踪或控球门槛。

## 底盘与驱动对照 · 2026-12-20

- 保留未提交的 V2.2 研究。以 `c39bd4e` 加本轮开始前的工作区为起点，记 `w=run/hardware-study`。原源码、工作区差异、原生程序、机械参数和逐局成绩已保存于 `$w/original`，可用 `sha256sum -c "$w/original/frozen.sha256"` 核验原程序和输入。驾驶默认仍使用 `traybot.json` 和 `boxes_mm.json`，两种研究反馈均关闭。
- `python tools/tilt_study.py --tmp /dev/shm --jobs 12 --out "$w/recheck"` 与原 104 局摘要相同。原版十组 Python 机械校核与历史 summary.csv 字节一致，另测 780 mm。原版 50 局非轮触地均为 drive_pack，其中 17 局总倾角峰值还不到 15°。原驱动舱宽 300、长 250、底面高 80 mm，轮轴高 110 mm。
- 先用本地同步 C++ 研究程序从零完整积分，从原清单按种子 730553 固定 210 局，工况和参数在 `single.json`、`combined.json`。第一轮 `bash "$w/build.sh"`、`python "$w/stage.py"`，原版 146/210，逐局通过标记与峰值均匹配。只提高轮端连续额定值到 5 或 6 N·m 对应 161、165。只提高转速拐点/空载值 146，缩短驱动舱 148，只换 250 mm 轮含轮重增加 141，480 mm 轮距 151。单因素仅用于灵敏度分析，不作为交付车型。未开启短时峰值。
- 第二轮 `bash "$w/lab-build.sh"`、`python "$w/combos.py"`，上下分舱、6 N·m、原轮距下 220/250/280 mm 分别 167/168/167 局。280 mm 加宽至 480 mm 为 163。另用 `python "$w/inertia.py"` 在隔局取样的 105 局检查折算惯量 0.001875/0.0045/0.00906 kg·m²，宽轮距下 250 mm 均为 87，280 mm 为 83/84/82。初筛宽轮距时按原路面生成障碍，但旧评分器用车轮标称位置检查是否通过中心。已修正为按实际路面中心检查。保留 420 mm 轮距的三种车型不受此差异影响。开发统计仅用于筛选。
- 冻结 `hardware.json` 内 d220、d250、d280。轮径 220、250、280 mm，静态离地 85、100、115 mm，两层机舱合计 7.5 kg，轮重与直径同比增加，单轮连续 6 N·m，320/420 rpm。托盘、4 N·m 云台、速度请求、摩擦、延时、公共限幅和评分保持原值。按后续要求只比较原清单。先前另生成的工况及中断试验存入 `$w/exploratory`，全部排除，原沟槽深度和宽度均不改。

### 新底盘全车验收与倾角排查 · 2026-12-20

- 在工程目录下设 `w=run/hardware-study`、`export PYTHONPATH="$PWD/tools" OPENBLAS_NUM_THREADS=1`。原车复用冻结的 `$w/original/cases.csv`，重新逐条核对基线回放、帧数、判定和终止类型。两款大轮车用 `python tools/hardware_study.py --exe "$w/native" --group original --hardware "$hw" --jobs 16 --tmp /dev/shm --out "$w/$hw-original"`，`hw` 分别为 d250、d280。正式路面清单指纹 `70b9129ee069fc9c0820e38c9d58a47195353f4fd0a70ff10d1eb87cd9c33a17`。固定清单中的每个种子，逐局核对原命令仅多了车型。早期脚本保存在 `$w/exploratory`，最终脚本只保留原清单与其子集。用 `python "$w/reference.py"` 重算汇总，核对两车及 d220 子集原记录。紧凑摘要见 [reference/hardware-study.json](reference/hardware-study.json)。
- 原清单 90% 需 2,358 局。D250 通过 2,364，增 197 退 12，碰框 38，倾角 76。D280 通过 2,374，增 224 退 29，碰框 29，倾角 78。原车和两款车共同通过的 2,150 局中，球距 RMS 分别为 4.664、4.369、4.432 mm。标准 1.2 m/s 混合路线均过 16/16，但球距 RMS 从 3.22 增至 3.87、4.04 mm。混合路线总计 101、102、90 局通过，共 108 局。保持 D250 为下一轮首选，D280 做台阶对照。D220 仅以 `--group depths --hardware d220` 复测 `$w/d220-depths`。原清单中 36 组完全配对槽深共 216 局，原车和 D220、D250、D280 各通过 155、165、181、182。原 50 和 80 mm 深度均保留。
- 机械和接口验证执行 `python -m unittest -v test_design` 7/7、`python tools/check_hardware.py --out "$w/verify-preflight"` 44/44，含两种立柱模式与 780 mm 额外高度。两轮预算表相同。接口自测 `reference/smoke.cpp` 通过，`sha256sum -c reference/baseline.sha256` 14/14。执行 `cmake --build build --parallel` 和 `ctest --test-dir build --output-on-failure`，无窗口 85/85、换 `build-ui` 目录 88/88。Python `python -m unittest discover -v -s tests -p '*.py'` 38/38。日志在 `$w/*ctest.log`、`$w/verify-*.log`。
- `python "$w/stages.py"` 和 `python "$w/extra.py"` 分别 75/75 和 42/42。实际命令保存在 `stages/report.json`、`extra/report.json`。三车型在 1 ms 的 M1 各 4/4，M2 各 5/5。D250 和 D280 的 M3 在 1 ms、0.5 ms 各 2/2，M4 两步长各 20/20（需 18/20）。D220 仅测 1 ms M3，2/2。两款大轮车另用 `./build-ui/traybot drive --controller mpc21 --drive-profile sport --hardware "$hw" --headless --inputs reference/sport --duration-s 90 --out "$w/$hw-drive"`，各 90,000 帧无丢失，球距峰值 19.08、18.37 mm。两次驾驶和重复验证产生的部分逐帧文件已校验并压成 `frames.tar.zst`。此次未重新实测窗口帧率、手柄和实物。
- 倾角诊断执行 `python tools/drive_probe.py --hardware d250 --exe build/traybot --source "$w/d250-original/cases.csv" --out "$w/tilt-d250-contact" --tmp /dev/shm --jobs 8`，D280 换为 `--hardware d280 --exe "$w/native-probes" --source "$w/d280-original/cases.csv" --out "$w/tilt-d280" --jobs 15`，程序逐字节一致。共 616 局。首次输出 JSON 时计数类型报错，已改为 Python 整数，D250 重跑 304 条与首次 CSV 一致。补充限幅接触分类后，旧列仍全部一致。用 `python "$w/base_contact.py"` 与 `python "$w/probe_stats.py"` 核对原车 104 局和两款车的 154 局。更正冲击报告原车横滚占主导计数为 54/104，原案和复测均支持该值。
- 越过 35° 后继续积分，D250 触地 44、碰框 19、落球 13，D280 分别 50、21、7。无一恢复。前 150 ms 内按轮累计的限幅时间，离地占 69.0%、50.1%，接地用满连续扭矩占 29.3%、48.4%。假想提高到 8 N·m 和 420/560 rpm，界内跑完 15、21 局，全项通过 0、1 局。诊断曲线与 35° 后的轨迹不进入正式路测。
- `python "$w/pair.py"` 将 28° 下坡 1.2 m/s、80 mm 双轮槽 0.6 m/s（种子 0）按两款车、四条曲线和 1/0.5 ms 重算 32 局，证据在 `slope-braking/`。D280 下坡连续 150 ms 双轮接地且制动力矩受限。增扭后两步长均通过。D250 深槽增扭后车身稳住，球距峰值仍有 178.69、166.76 mm，超过 100 mm。1 ms 时碰框，半步长时未碰框。需保留该接触敏感性。
- 用 `python "$w/retest.py" d250` 和同命令的 d280 重放 19 对、36 对，覆盖所有退步及部分新增成功，模型和轨迹一致，失败片段在 `d250-verify/`、`d280-verify/`。用 `tools/v21.py --verify` 抽查默认上坡、凹坑和两种单轮台阶共 4 局，判定与回放一致，见 `final-default/`。两车正式深槽和文档下坡诊断用 `build/traybot replay --verify` 复验，首个差异均为空。
- 下一次从[底盘报告的复验命令](docs/Chassis.md#复验)开始，或先运行 `./build/traybot road --headless --controller mpc21 --stabilization recovery --hardware d280 --terrain downhill --grade-deg 28 --target-mps 1.2 --side both --observe-tilt --probe-drive torque --dt-ms 1 --out run/d280-downhill-probe`。已在 `$w/documented` 复现，球距 74.28 mm。优先排查 D250 单轮离地的横滚和标准路线稳球退步。保留 35°，不提高正式扭矩、不改默认车、不新增限速。现阶段结果仅为原清单仿真，未证明新驱动硬件可持续输出，也未对新路面做独立验收。

## D250 连续力矩选型 · 2026-12-20

- 用户要求在同一套 D250 上比较每轮最大连续扭矩 6、7、8 N·m，选型后切为默认。原基线在 `run/hardware-study/d250-original`。设 `z=run/d250-torque`、`export PYTHONPATH="$PWD/tools" OPENBLAS_NUM_THREADS=1`。冻结 `$z/native`、`freeze.tgz`、`freeze.sha256`、`catalog-before.json` 和 `baseline.csv`。保留 320/420 rpm 拐点和空载转速、制动按同档连续上限、原传动惯量、云台各 4 N·m、原控制与速度指令。禁用短时峰值。新增接地滑移 RMS、单轮驱动及制动峰值和双轮净制动机械功率。此前最小力矩余量以 4 初始化，已改为各轴额定值，选型不用此字段。
- `python "$z/before.py"` 核对 2,619 行原记录、历史指纹及 28° 下坡和双轮深槽各三档。首次检查要求三档 XML 同摘要，因新档位的两个车轮 ctrlrange 会相应变化而中断。修正为同档核对摘要，跨档检查实际几何与除轮端上限外的参数，6 个预检通过。用 `python tools/check_hardware.py --exe "$z/native" --out "$z/preflight"` 通过 77/77。D250 额定值变化不改变 15.8 kg 质量和 100 mm 离地间隙。830 mm 固定质量、30° 静态估算每轮余量分别为 0.989、1.700、1.700 N·m。
- 全量执行 `bash "$z/execute.sh" 6 6`、`bash "$z/execute.sh" 7 8` 和 `bash "$z/execute.sh" 8 8`。按原 V2.1 清单的种子和顺序，用 `tools/hardware_study.py --group original --hardware d250 --wheel-nm N` 运行。先检查常规 567 局和 16 条标准 1.2 m/s 混合路线。按整体成功率、退步工况、三档共同通过的球距、滑移、速度和制动功率综合选型。最终以 `python tools/torque_report.py "$z"` 核对全量摘要。

### 结果与默认车型切换 · 2026-12-20

- 用 `python tools/torque_report.py "$z" >"$z/report.json"`、`bash "$z/final-comparison.sh"` 复核 7,857 局。按顺序 6/7/8 N·m 通过 2,364、2,376、2,385 局（90.26%、90.72%、91.07%）。每档常规 567/567、标准路线 16/16、制动 12/12。6 N·m 逐局模型、回放、终止、评分及主要指标与冻结表一致。用 `python "$z/validate-xml.py"` 抽取九类地面各一例，27 份 XML 仅左右轮 ctrlrange 不同。证据 `$z/n{6,7,8}/{plan.json,cases.csv,summary.json}`、[版本内摘要](reference/d250-torque.json)。共同通过的 2,358 局球距 RMS 均值为 4.839、4.697、4.626 mm。接地滑移 RMS 为 0.01760、0.01699、0.01693 m/s。各档所有工况双轮净制动功率峰值为 488、607、694 W。
- `python "$z/changed.py"` 对通过判定有变化的 33 局跑 3 档 × 2 步长共 198 局，与原步长回放及模型摘要核对，首个异常和球距峰值的轨迹保存在 `$z/recheck/`。1/0.5 ms 各通过 6/7、18/17、24/27 局。8 N·m 相比 6 N·m 增 27 退 6、碰框 38 → 25，倾角失败 76 → 60。相比 7 N·m 增 14 退 5。选择 8 N·m，仍有 234 局失败。实际驱动电流、发热、制动吸收和传动惯量未用实物验证。
- `python "$z/tray.py"` 复查原车与三档 D250 标准混合路线共 64 局，电机功率和接地滑移与遥测复算一致。新增 `target_qp/target_qr`，区分原始目标、经速度和加速度限制后的参考角和积分后的实际角。实验程序用 `bash "$z/build-servo.sh"` 的未调参 `servo100` 和 `bash "$z/variants.sh"` 的四个试验副本，保持原始头文件，分别仅改变 control.cpp 或同时改变 mpc.cpp 中的频率调用。用 `python "$z/response.py"`、`python "$z/motion_analysis.py"` 和 `python "$z/chart.py"` 对齐双轮沟槽冲击并绘图，证据 `$z/response/`、[云台对照表](reference/d250-servo.tsv)及[报告](docs/Torque.md)。240 局都通过，48 局原控制回放均与主清单匹配。正式程序只增记录，不改反馈或 MPC 参数。
- 16 条标准路线按 6、7、8 N·m 的全程球距 RMS 分别为 3.872、4.247、4.552 mm。冲击前 50 ms 到后 280 ms 的局部俯仰跟踪误差 RMS 为 0.694、0.823、0.928°。8 N·m 只调快内环 25% 后跟踪误差降到 0.800°，全程球距却增至 4.742 mm。同步调整预测也有 4.736 mm。保留原 39 rad/s，不能把短时跟踪误差解释为已确定的电机固定延迟。
- 原生和离线校核以 D250 为默认，`hardware.json` 内单轮连续和峰值同为 8，峰值时长为 0。控制器选择沿用原有逻辑。原始 `traybot.json` 和 `boxes_mm.json` 未变。自动复原 V1/V2/V2.1 清单时显式选择 base，回放采用归档参数。用 `bash "$z/final-verify.sh"` 在两个目录构建和 CTest，无窗口 88/88、UI 91/91。设计测试 8/8、Python 测试 39/39、装配和几何 77/77，额外核验默认十组与 780 mm、原车十组和 14 项基线校验。M1、M2、M3、M4 用 `python "$z/stages.py"` 每档 53/53，含 M3、M4 两种步长。用 `python "$z/stages.py" --default` 和 `python "$z/changed.py" --default` 在最终程序省略硬件参数，53 局阶段试验和 66 局判定变化复测的回放均与 8 N·m 对应记录一致。证据在 `$z/{stages,default-stages,recheck,default-recheck}`。
- 历史抽查 `bash "$z/default-legacy.sh"`，V1/V2 nominal 120 局，V2.1 四局，原车倾角 104 局摘要均一致。另测 `tools/gimbal.py --hardware base` 40 局与存档回放一致（含原有 5 局失败），`arena.py` 原车中心起点摘要一致。复测原车静止 12 局、接触诊断 216 局。用 `bash "$z/drive.sh"` 经 UI 构建的无窗口模式回放 `reference/sport` 90 秒并交叉复验。默认 D250 球距峰值 19.08 mm，原车 18.30 mm，均通过且回放无差异。实体手柄、窗口帧率与实机电机未重测。本轮记录约 366 MB，部分大文件在各试验的 `signals.tar.zst` 内，重复复验的相同逐帧数据已移除。
- 下一条复现命令为 `./build/traybot road --headless --controller mpc21 --stabilization recovery --terrain route --target-mps 1.2 --side both --relief-mm 20 --length-m 6 --grade-deg 12 --out run/recheck-default-route`。可参考 [三档对照](docs/Torque.md#复验)。后续建议联合优化车身纠偏和托盘支点加速度补偿，同时保留整套原始清单及常规路线的球距评估。

## 提交前复测与数据清理 · 2026-12-20

在独立目录中从 Git 暂存区取出源码，用 `TB_COMPILE_JOBS=5 bash restore.sh --gui` 重新下载依赖并构建。无窗口版通过 88/88，桌面版通过 91/91。进入 `TrayBot-C/` 后设置 `PYTHONPATH="$PWD/tools"`，运行 `python -m unittest -v test_design` 和 `python -m unittest discover -v -s tests -p '*.py'`，分别通过 8/8 和 39/39。`sha256sum -c reference/baseline.sha256` 核对了全部 14 个只读基线文件。

本轮用已保存的逐场结果重算三档统计，另选代表性试验重新仿真。没有再跑全部 7,857 场。日志在本机仓库根目录的 `logs/publish-20261220/`。

- `python tools/torque_report.py run/d250-torque` 的输出与 `reference/d250-torque.json` 逐字节一致。用新构建重跑了 12 场底盘和扭矩试验。8 场通过，4 场复现原来的失败。两场深槽倾角越界，一场台阶试验倒地，另一场台阶试验跑到终点但球距超标。所有场次的模型、回放、终止原因、评分和球距都与原记录一致。
- 按[三档过槽示例](docs/Torque.md#复验)重跑 12° 坡、20 mm 障碍、1.2 m/s、种子 0。三档的回放摘要与 `reference/d250-servo.tsv` 一致。省略车型和扭矩时用的是 D250，四轴连续上限为 8、8、4、4 N·m。该场球距峰值 35.84 mm，低于 100 mm，回放 16,000 帧无差异。
- 原车文档的 10 条路测和演示命令在无窗口模式下全部通过。D250 的 8° 演示和 `reference/sport` 的 90 秒驾驶指令也通过，后者球距峰值 19.08 mm。没有重测桌面帧率、实体手柄或实车。
- 从 GitHub 下载 `v2.0.0` 证据包，核对 SHA-256 后在独立目录恢复 11,999 个文件。原开发目录的 44 份历史回放与包内文件逐个比对一致，已清掉这些本地副本。需要回放时运行 `python3 tools/restore_reports.py`。网页、视频和逐场指标保留，`python3 tools/reproduce.py audit` 核对 10,476 场全部一致。
- 同时清掉了上述 12 场试验及其重复复验中可重建的逐帧文件。保留输入、配置、结果表和失败片段。将原车冲击试验完整压缩为 `run/v22-study.tar.zst`，逐项核对归档后移除展开的副本。手柄实录和早期归档校验通过。`run/` 实际占用从 2.42 GiB 降至 1.32 GiB。[恢复和校验方法](docs/Restore.md#v21-诊断与本地归档)可查到保留内容。

下次可以先复测这条路线，对照车身俯仰、托盘跟踪误差和球距的峰值时刻。

~~~bash
./build/traybot road --headless --controller mpc21 --stabilization recovery \
  --terrain route --target-mps 1.2 --side both --relief-mm 20 --length-m 6 \
  --grade-deg 12 --out run/recheck-default-route
./build/traybot replay --run run/recheck-default-route --verify --out run/recheck-default-verify
~~~
