# 冲击诊断、D250 和轮矩选择

[历次交接](README.md) · [当前进度](../../../STATUS.md)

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

- 2026-12-20，本轮按用户要求先测完、评估能否泛化达到 90%。原版 `d346e9a`，临时开发版本为 `run/goal90/frozen`。技术说明与复核入口见 [逐轮离地试验](../../WheelContact.md)。仅将车轮承载、反力矩和离地判断保留在诊断链。未把这批联动力矩增益投入默认控制。没有放宽 35° 车身相对世界竖直的倾角门槛，也没有改变指令、限幅、地形、扰动、积分周期、评分或分母。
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
- 按仓库根目录 `du -sB1 .` 实际分配空间，从约 3.85 GiB 降至 1.69 GiB，释放约 2.16 GiB。清理多次构建、临时筛选、重复回放和无须保留的逐帧数据。保留 `results/`、验收报告与样本、在用构建、依赖和实驾输入。历史大包 `dev-traces.tar.zst`、`development.tar.zst` 已由[精简归档](../../Restore.md#v21-诊断与本地归档)取代，不再提供全部早期调参轨迹。
- 把 4 份本地归档实际解压至临时目录，核验文件摘要和归档内容，16 个实驾 `replay.bin` 均与各自的指标文件匹配。`sha256sum -c reference/baseline.sha256` 通过，`python tools/reproduce.py audit` 核对 V1、V2 共 10,476 局一致。见 `restore-check.log`。下一条复核命令为 `python tools/wheel_contact.py --varied --tmp /dev/shm --jobs 8 --out run/recheck-wheel-96 && cmp reference/wheel-contact-96.json run/recheck-wheel-96/summary.json`。

## V2.2 研究 · 越过 35° 后能否恢复

- 起点 `c39bd4e`。2026-12-20 按用户要求重新评估倾角门槛、离地与落地恢复。用 `python tools/wheel_contact.py --varied --tmp /dev/shm --jobs 8 --out run/v22-study/recheck-wheel-96` 复现，摘要与 Git 参考一致。增加仅限自动 road 的 `--observe-tilt` 诊断，继续真实物理积分到触地、碰框、落球或原时限，越界计入原始失败。保持原控制、动力学、原始速度和评分区间。
- 记 `b=run/v22-study`，`a=run/goal90`。原生编译和 CTest 79/79。用 `python "$a/frozen-study/rebuild.py" --out "$b/observed"` 重建未采纳的试验版。`python tools/tilt_study.py --paired "$a/evidence/paired.tsv" --side old --jobs 12 --tmp /dev/shm --out "$b/observe-old"`，另一组改为 `--side new --exe "$b/observed/build/traybot" --out "$b/observe-new"`。初次汇总发现 NumPy 整数无法序列化，已修复重跑，逐局表字节相同。
- 取原始清单和原留出清单中所有倾角终止局，种子见 `observe-{old,new}/cases.csv` 的命令列。295 次初始模型和越界前（含当步）回放 SHA-256 均与原始记录一致。原清单 V2.1 104 局中触地 55、碰框 33、落球 16。旧候选 119 局中触地 105、碰框 7、落球 7。越界到终止的中位时间 137 和 99 ms。另 34 和 38 局留出试验同样全部失败，无一回到 35° 内。不据此将 35° 视作普适物理上限。下一步在冲击首段对照轮速、俯仰和偏航反馈。

### 首轮反馈对照 · 2026-12-20

- 检索了受约束两轮倒立摆相平面与吸引域、防滑优先级、落地冲击不变控制、推车球盘观测与移动操作 MPC 文献，适用性和原始链接见 [冲击研究](../../ImpactStudy.md)。开发比较用 `PYTHONPATH=tools python run/v22-study/dev/comparison.py`，原生同步仿真，26 局从零积分，初始版 8 局通过，强制离地轮速同步仅 3 局，增加俯仰与横滚联合补偿 12 局。扩大到 240 局开发集后联合补偿平均保护时长上升，未选用。开发阶段脚本只留本地，短时对照不作正式成绩。
- 冻结 `--impact-feedback` 方案 A。只给原轮端力矩加入按冲击、侧倾和意外偏航加权的俯仰相平面反馈，MPC 规划、限幅、正式评分与指导速度不变。冻结前 `python tools/generalization.py --validation-v22 --list` 指纹 `a0a7a12a76d0b498c765256ac18220e0a6f157d10feaa06f695b0434fb7d9578`，用 20261220 生成 40 组共 480 局。完整命令和种子保存在两份 `cases.csv`。代码指纹见 `run/v22-study/feedback-lock.sha256`。三局试跑及单轮撞台 `replay --verify` 一致。
- `python tools/generalization.py --validation-v22 --jobs 7 --tmp /dev/shm --out run/v22-study/validation-base`，候选加 `--exe run/v22-study/frozen --impact-feedback --baseline run/v22-study/validation-base/cases.csv`，并发 15，输出 `validation-feedback`。通过 306 → 322，增加 21，退步 5。入障速度 480/480 一致。两版共同通过的 301 局平均峰值从 29.82 升至 30.42 mm。全组碰框 34 → 36，触地 1 → 4，倾角终止 37 → 39。证据 `valid-result.json`。
- 用 `bash run/v22-study/build-abl.sh` 独立重建只在实验目录使用的无应急降速版本。分别执行 `python run/v22-study/ablate.py validation-base-off run/v22-study/validation-base 5` 和反馈组对应命令。曾触发的 161 和 163 局从零复算，其余沿用同一轨迹。两版取得 306、322，仍增 21 退 5。未向正式程序添加取消保护的开关。复跑全部退步局，见 `conflicts.log`。4 局来自上下坡，1 局来自混合路。此后 480 局转为回归数据，不能再用作修改版的盲测。

### 负载与球位加权 · 2026-12-20

- A 原清单用 `python tools/v21.py --exe run/v22-study/frozen --impact-feedback --tmp /dev/shm --jobs 15 --out run/v22-study/main-feedback`。基线取 `run/goal90/observer-v21/cases.csv`，已按 Git 原始清单核对命令、模型、回放与判定。配对 2,179 → 2,189，增 34 退 24。台阶净增 14，但上下坡合计净少 9 局。A 冻结时的源码与可执行文件校验见 `run/v22-study/study-a/files.sha256`。重建 26 局筛选用 `bash run/v22-study/repeat-lab.sh repeat2`，初次重建 `repeat/comparison.csv` 与原件逐字节相同。
- B 的 `--weighted-feedback` 在 A 上按原负载估计和球距外推值衰减，缺失任一轴估计时撤销附加力矩。参数、动机及参照文献在[研究报告](../../ImpactStudy.md)。B 冻结前确定第二批指纹 `7ec2c68495dfa718293ff3c166f1b5faf3ffa0dd952ba517b597db69d496aa73`，种子 20261221。代码及程序摘要见 `run/v22-study/weighted-lock.sha256`。
- 仍记 `b=run/v22-study`。第二批基线 `python tools/generalization.py --exe "$b/frozen" --validation-v22 20261221 --jobs 13 --tmp /dev/shm --out "$b/val2-base"`，B 用 `python tools/generalization.py --exe "$b/weighted" --weighted-feedback --validation-v22 20261221 --baseline "$b/val2-base/cases.csv" --jobs 15 --tmp /dev/shm --out "$b/val2-weighted"`。入障速度 480 对一致，314 → 318，增 7 退 3，碰框 33 → 34。按 12 局成组重采样的通过率变化区间含零。复跑第一批改种子为 20261220，基线 `validation-base`，输出 `validation-weighted`，并发 6，306 → 315，增 9 退 0。5 个已知退步局均恢复，独立复跑摘要匹配。对照结果在 `blind-a.json`、`blind-b.json`、`regression-b.json`。
- 同步用 `bash "$b/build-abl.sh"` 与 `python "$b/ablate.py" val2-base-off "$b/val2-base" 5` 和 `python "$b/ablate.py" val2-weighted-off "$b/val2-weighted" 6`，各重算 161 和 155 局。第二批关闭应急降速后 314 → 319，增 7 退 2，碰框 32 → 35。证据 `valid2-off-result.json`。现有研究均未引入额外限速。
- `python tools/tilt_study.py --jobs 5 --tmp /dev/shm --out "$b/limits-old"` 及前述旧候选 `--side new` 的 `limits-new`，补测越界前 150 ms 的接触和执行器限幅。原版 92/104 局、旧候选 114/119 局整个窗口始终至少一侧轮端受限。原版最短 122 ms，云台只在 16/104 局触发限幅。对照见 `reference/tilt-study-104.json`。上坡反例种子 934901，A 在总倾角 20.35° 时驱动组件触地。关键片段在 `pair-297-{a,b,c}/window.npz`。触地是验收失败，未进一步试验其后能否重新站稳。

### 研究结论与复验交接 · 2026-12-20

- B 原清单执行 `python tools/v21.py --exe "$b/weighted" --weighted-feedback --tmp /dev/shm --jobs 13 --out "$b/main-weighted"`。用 `python tools/feedback_report.py run/goal90/observer-v21/cases.csv "$b/main-weighted/cases.csv" > "$b/main-b.json"` 配对 V2.1。2,179 → 2,190（83.62%），增 21 退 10，距 2,358 还差 168 局。碰框 105 → 108，触地 50 → 48，倾角终止 104 → 101。共同成功的 2,169 局球距 RMS 均值 4.65 → 4.73 mm。常规 567/567，但 1.2 m/s 混合路线由 16/16 降为 15/16。失分局 `delivery/routes/v2/route-20-both-v1.2-l6-g12` 偏航 MAE 0.10867 rad/s，门槛 0.10。原清单共 6 局球距超标、4 局跟踪超标导致退步。用 `PYTHONPATH=tools python "$b/regressions.py"` 重放原始 10 对和第二批独立样本 3 对退步，模型、回放和通过标志全部一致，证据在 `retreats/`。两项研究均未启用为默认值。
- 无窗口与 UI 目录分别用 `cmake --build build --parallel 4`、`cmake --build build-ui --parallel 5`，再分别用 `ctest --test-dir build --parallel 3 --output-on-failure` 和同参数的 `build-ui` 目录，82/82、85/85 通过。`PYTHONPATH=tools python -m unittest discover -v -s tests -p '*.py'` 32/32。用 `g++ -std=c++20 -Wall -Wextra -Werror -pedantic reference/smoke.cpp -o "$b/iface" && "$b/iface"` 核对接口。`sha256sum -c reference/baseline.sha256` 14 项一致。最终程序上用 `tools/v21.py --verify` 抽验上坡、凹坑及两种单轮台阶 4 局，另用 `build/traybot replay --verify` 检查继续积分、A、B 各一例，首个差异均为空。原版 2,619 局使用此前的完整记录核对，未在最终程序上全量重复积分原版。未测实机、实际手柄驾驶和新路面硬件。
- 五份主比较汇总与[参考摘要](../../../reference/impact-pairs.tsv)一致，文档命令经 Bash 语法核对，错误组合与驾驶模式下的研究开关均被拒绝。证据见 `run/v22-study/final-*.log`、`replay-final.log` 和 `regressions.log`。本轮完整逐帧临时文件已压缩成保留首个违规、入障及终止前后的 `window.npz`，对照完整回放摘要后逐字段检查。重画[对照曲线](../../impact-traces.png)与原图 SHA-256 一致。研究目录约 150 MiB，未改动只读基线。
- 下次先用 `d=$(mktemp -d run/tilt-check-XXXXXXXX) && python tools/tilt_study.py --tmp /dev/shm --jobs 8 --out "$d/check" >"$d/test.log" 2>&1 && cmp reference/tilt-study-104.json "$d/check/summary.json"`。两组反馈全量命令见[研究报告](../../ImpactStudy.md)。建议先试受限的左右轮力矩分配，再验证轮、盘、球联合预测。两项尚未实施，未据局部成绩改变 35°、跟踪或控球门槛。

## 底盘与驱动对照 · 2026-12-20

- 保留未提交的 V2.2 研究。以 `c39bd4e` 加本轮开始前的工作区为起点，记 `w=run/hardware-study`。原源码、工作区差异、原生程序、机械参数和逐局成绩已保存于 `$w/original`，可用 `sha256sum -c "$w/original/frozen.sha256"` 核验原程序和输入。驾驶默认仍使用 `traybot.json` 和 `boxes_mm.json`，两种研究反馈均关闭。
- `python tools/tilt_study.py --tmp /dev/shm --jobs 12 --out "$w/recheck"` 与原 104 局摘要相同。原版十组 Python 机械校核与历史 summary.csv 字节一致，另测 780 mm。原版 50 局非轮触地均为 drive_pack，其中 17 局总倾角峰值还不到 15°。原驱动舱宽 300、长 250、底面高 80 mm，轮轴高 110 mm。
- 先用本地同步 C++ 研究程序从零完整积分，从原清单按种子 730553 固定 210 局，工况和参数在 `single.json`、`combined.json`。第一轮 `bash "$w/build.sh"`、`python "$w/stage.py"`，原版 146/210，逐局通过标记与峰值均匹配。只提高轮端连续额定值到 5 或 6 N·m 对应 161、165。只提高转速拐点/空载值 146，缩短驱动舱 148，只换 250 mm 轮含轮重增加 141，480 mm 轮距 151。单因素仅用于灵敏度分析，不作为交付车型。未开启短时峰值。
- 第二轮 `bash "$w/lab-build.sh"`、`python "$w/combos.py"`，上下分舱、6 N·m、原轮距下 220/250/280 mm 分别 167/168/167 局。280 mm 加宽至 480 mm 为 163。另用 `python "$w/inertia.py"` 在隔局取样的 105 局检查折算惯量 0.001875/0.0045/0.00906 kg·m²，宽轮距下 250 mm 均为 87，280 mm 为 83/84/82。初筛宽轮距时按原路面生成障碍，但旧评分器用车轮标称位置检查是否通过中心。已修正为按实际路面中心检查。保留 420 mm 轮距的三种车型不受此差异影响。开发统计仅用于筛选。
- 冻结 `hardware.json` 内 d220、d250、d280。轮径 220、250、280 mm，静态离地 85、100、115 mm，两层机舱合计 7.5 kg，轮重与直径同比增加，单轮连续 6 N·m，320/420 rpm。托盘、4 N·m 云台、速度请求、摩擦、延时、公共限幅和评分保持原值。按后续要求只比较原清单。先前另生成的工况及中断试验存入 `$w/exploratory`，全部排除，原沟槽深度和宽度均不改。

### 新底盘全车验收与倾角排查 · 2026-12-20

- 在工程目录下设 `w=run/hardware-study`、`export PYTHONPATH="$PWD/tools" OPENBLAS_NUM_THREADS=1`。原车复用冻结的 `$w/original/cases.csv`，重新逐条核对基线回放、帧数、判定和终止类型。两款大轮车用 `python tools/hardware_study.py --exe "$w/native" --group original --hardware "$hw" --jobs 16 --tmp /dev/shm --out "$w/$hw-original"`，`hw` 分别为 d250、d280。正式路面清单指纹 `70b9129ee069fc9c0820e38c9d58a47195353f4fd0a70ff10d1eb87cd9c33a17`。固定清单中的每个种子，逐局核对原命令仅多了车型。早期脚本保存在 `$w/exploratory`，最终脚本只保留原清单与其子集。用 `python "$w/reference.py"` 重算汇总，核对两车及 d220 子集原记录。紧凑摘要见 [reference/hardware-study.json](../../../reference/hardware-study.json)。
- 原清单 90% 需 2,358 局。D250 通过 2,364，增 197 退 12，碰框 38，倾角 76。D280 通过 2,374，增 224 退 29，碰框 29，倾角 78。原车和两款车共同通过的 2,150 局中，球距 RMS 分别为 4.664、4.369、4.432 mm。标准 1.2 m/s 混合路线均过 16/16，但球距 RMS 从 3.22 增至 3.87、4.04 mm。混合路线总计 101、102、90 局通过，共 108 局。保持 D250 为下一轮首选，D280 做台阶对照。D220 仅以 `--group depths --hardware d220` 复测 `$w/d220-depths`。原清单中 36 组完全配对槽深共 216 局，原车和 D220、D250、D280 各通过 155、165、181、182。原 50 和 80 mm 深度均保留。
- 机械和接口验证执行 `python -m unittest -v test_design` 7/7、`python tools/check_hardware.py --out "$w/verify-preflight"` 44/44，含两种立柱模式与 780 mm 额外高度。两轮预算表相同。接口自测 `reference/smoke.cpp` 通过，`sha256sum -c reference/baseline.sha256` 14/14。执行 `cmake --build build --parallel` 和 `ctest --test-dir build --output-on-failure`，无窗口 85/85、换 `build-ui` 目录 88/88。Python `python -m unittest discover -v -s tests -p '*.py'` 38/38。日志在 `$w/*ctest.log`、`$w/verify-*.log`。
- `python "$w/stages.py"` 和 `python "$w/extra.py"` 分别 75/75 和 42/42。实际命令保存在 `stages/report.json`、`extra/report.json`。三车型在 1 ms 的 M1 各 4/4，M2 各 5/5。D250 和 D280 的 M3 在 1 ms、0.5 ms 各 2/2，M4 两步长各 20/20（需 18/20）。D220 仅测 1 ms M3，2/2。两款大轮车另用 `./build-ui/traybot drive --controller mpc21 --drive-profile sport --hardware "$hw" --headless --inputs reference/sport --duration-s 90 --out "$w/$hw-drive"`，各 90,000 帧无丢失，球距峰值 19.08、18.37 mm。两次驾驶和重复验证产生的部分逐帧文件已校验并压成 `frames.tar.zst`。此次未重新实测窗口帧率、手柄和实物。
- 倾角诊断执行 `python tools/drive_probe.py --hardware d250 --exe build/traybot --source "$w/d250-original/cases.csv" --out "$w/tilt-d250-contact" --tmp /dev/shm --jobs 8`，D280 换为 `--hardware d280 --exe "$w/native-probes" --source "$w/d280-original/cases.csv" --out "$w/tilt-d280" --jobs 15`，程序逐字节一致。共 616 局。首次输出 JSON 时计数类型报错，已改为 Python 整数，D250 重跑 304 条与首次 CSV 一致。补充限幅接触分类后，旧列仍全部一致。用 `python "$w/base_contact.py"` 与 `python "$w/probe_stats.py"` 核对原车 104 局和两款车的 154 局。更正冲击报告原车横滚占主导计数为 54/104，原案和复测均支持该值。
- 越过 35° 后继续积分，D250 触地 44、碰框 19、落球 13，D280 分别 50、21、7。无一恢复。前 150 ms 内按轮累计的限幅时间，离地占 69.0%、50.1%，接地用满连续扭矩占 29.3%、48.4%。假想提高到 8 N·m 和 420/560 rpm，界内跑完 15、21 局，全项通过 0、1 局。诊断曲线与 35° 后的轨迹不进入正式路测。
- `python "$w/pair.py"` 将 28° 下坡 1.2 m/s、80 mm 双轮槽 0.6 m/s（种子 0）按两款车、四条曲线和 1/0.5 ms 重算 32 局，证据在 `slope-braking/`。D280 下坡连续 150 ms 双轮接地且制动力矩受限。增扭后两步长均通过。D250 深槽增扭后车身稳住，球距峰值仍有 178.69、166.76 mm，超过 100 mm。1 ms 时碰框，半步长时未碰框。需保留该接触敏感性。
- 用 `python "$w/retest.py" d250` 和同命令的 d280 重放 19 对、36 对，覆盖所有退步及部分新增成功，模型和轨迹一致，失败片段在 `d250-verify/`、`d280-verify/`。用 `tools/v21.py --verify` 抽查默认上坡、凹坑和两种单轮台阶共 4 局，判定与回放一致，见 `final-default/`。两车正式深槽和文档下坡诊断用 `build/traybot replay --verify` 复验，首个差异均为空。
- 下一次从[底盘报告的复验命令](../../Chassis.md#复验)开始，或先运行 `./build/traybot road --headless --controller mpc21 --stabilization recovery --hardware d280 --terrain downhill --grade-deg 28 --target-mps 1.2 --side both --observe-tilt --probe-drive torque --dt-ms 1 --out run/d280-downhill-probe`。已在 `$w/documented` 复现，球距 74.28 mm。优先排查 D250 单轮离地的横滚和标准路线稳球退步。保留 35°，不提高正式扭矩、不改默认车、不新增限速。现阶段结果仅为原清单仿真，未证明新驱动硬件可持续输出，也未对新路面做独立验收。

## D250 连续力矩选型 · 2026-12-20

- 用户要求在同一套 D250 上比较每轮最大连续扭矩 6、7、8 N·m，选型后切为默认。原基线在 `run/hardware-study/d250-original`。设 `z=run/d250-torque`、`export PYTHONPATH="$PWD/tools" OPENBLAS_NUM_THREADS=1`。冻结 `$z/native`、`freeze.tgz`、`freeze.sha256`、`catalog-before.json` 和 `baseline.csv`。保留 320/420 rpm 拐点和空载转速、制动按同档连续上限、原传动惯量、云台各 4 N·m、原控制与速度指令。禁用短时峰值。新增接地滑移 RMS、单轮驱动及制动峰值和双轮净制动机械功率。此前最小力矩余量以 4 初始化，已改为各轴额定值，选型不用此字段。
- `python "$z/before.py"` 核对 2,619 行原记录、历史指纹及 28° 下坡和双轮深槽各三档。首次检查要求三档 XML 同摘要，因新档位的两个车轮 ctrlrange 会相应变化而中断。修正为同档核对摘要，跨档检查实际几何与除轮端上限外的参数，6 个预检通过。用 `python tools/check_hardware.py --exe "$z/native" --out "$z/preflight"` 通过 77/77。D250 额定值变化不改变 15.8 kg 质量和 100 mm 离地间隙。830 mm 固定质量、30° 静态估算每轮余量分别为 0.989、1.700、1.700 N·m。
- 全量执行 `bash "$z/execute.sh" 6 6`、`bash "$z/execute.sh" 7 8` 和 `bash "$z/execute.sh" 8 8`。按原 V2.1 清单的种子和顺序，用 `tools/hardware_study.py --group original --hardware d250 --wheel-nm N` 运行。先检查常规 567 局和 16 条标准 1.2 m/s 混合路线。按整体成功率、退步工况、三档共同通过的球距、滑移、速度和制动功率综合选型。最终以 `python tools/torque_report.py "$z"` 核对全量摘要。

### 结果与默认车型切换 · 2026-12-20

- 用 `python tools/torque_report.py "$z" >"$z/report.json"`、`bash "$z/final-comparison.sh"` 复核 7,857 局。按顺序 6/7/8 N·m 通过 2,364、2,376、2,385 局（90.26%、90.72%、91.07%）。每档常规 567/567、标准路线 16/16、制动 12/12。6 N·m 逐局模型、回放、终止、评分及主要指标与冻结表一致。用 `python "$z/validate-xml.py"` 抽取九类地面各一例，27 份 XML 仅左右轮 ctrlrange 不同。证据 `$z/n{6,7,8}/{plan.json,cases.csv,summary.json}`、[版本内摘要](../../../reference/d250-torque.json)。共同通过的 2,358 局球距 RMS 均值为 4.839、4.697、4.626 mm。接地滑移 RMS 为 0.01760、0.01699、0.01693 m/s。各档所有工况双轮净制动功率峰值为 488、607、694 W。
- `python "$z/changed.py"` 对通过判定有变化的 33 局跑 3 档 × 2 步长共 198 局，与原步长回放及模型摘要核对，首个异常和球距峰值的轨迹保存在 `$z/recheck/`。1/0.5 ms 各通过 6/7、18/17、24/27 局。8 N·m 相比 6 N·m 增 27 退 6、碰框 38 → 25，倾角失败 76 → 60。相比 7 N·m 增 14 退 5。选择 8 N·m，仍有 234 局失败。实际驱动电流、发热、制动吸收和传动惯量未用实物验证。
- `python "$z/tray.py"` 复查原车与三档 D250 标准混合路线共 64 局，电机功率和接地滑移与遥测复算一致。新增 `target_qp/target_qr`，区分原始目标、经速度和加速度限制后的参考角和积分后的实际角。实验程序用 `bash "$z/build-servo.sh"` 的未调参 `servo100` 和 `bash "$z/variants.sh"` 的四个试验副本，保持原始头文件，分别仅改变 control.cpp 或同时改变 mpc.cpp 中的频率调用。用 `python "$z/response.py"`、`python "$z/motion_analysis.py"` 和 `python "$z/chart.py"` 对齐双轮沟槽冲击并绘图，证据 `$z/response/`、[云台对照表](../../../reference/d250-servo.tsv)及[报告](../../Torque.md)。240 局都通过，48 局原控制回放均与主清单匹配。正式程序只增记录，不改反馈或 MPC 参数。
- 16 条标准路线按 6、7、8 N·m 的全程球距 RMS 分别为 3.872、4.247、4.552 mm。冲击前 50 ms 到后 280 ms 的局部俯仰跟踪误差 RMS 为 0.694、0.823、0.928°。8 N·m 只调快内环 25% 后跟踪误差降到 0.800°，全程球距却增至 4.742 mm。同步调整预测也有 4.736 mm。保留原 39 rad/s，不能把短时跟踪误差解释为已确定的电机固定延迟。
- 原生和离线校核以 D250 为默认，`hardware.json` 内单轮连续和峰值同为 8，峰值时长为 0。控制器选择沿用原有逻辑。原始 `traybot.json` 和 `boxes_mm.json` 未变。自动复原 V1/V2/V2.1 清单时显式选择 base，回放采用归档参数。用 `bash "$z/final-verify.sh"` 在两个目录构建和 CTest，无窗口 88/88、UI 91/91。设计测试 8/8、Python 测试 39/39、装配和几何 77/77，额外核验默认十组与 780 mm、原车十组和 14 项基线校验。M1、M2、M3、M4 用 `python "$z/stages.py"` 每档 53/53，含 M3、M4 两种步长。用 `python "$z/stages.py" --default` 和 `python "$z/changed.py" --default` 在最终程序省略硬件参数，53 局阶段试验和 66 局判定变化复测的回放均与 8 N·m 对应记录一致。证据在 `$z/{stages,default-stages,recheck,default-recheck}`。
- 历史抽查 `bash "$z/default-legacy.sh"`，V1/V2 nominal 120 局，V2.1 四局，原车倾角 104 局摘要均一致。另测 `tools/gimbal.py --hardware base` 40 局与存档回放一致（含原有 5 局失败），`arena.py` 原车中心起点摘要一致。复测原车静止 12 局、接触诊断 216 局。用 `bash "$z/drive.sh"` 经 UI 构建的无窗口模式回放 `reference/sport` 90 秒并交叉复验。默认 D250 球距峰值 19.08 mm，原车 18.30 mm，均通过且回放无差异。实体手柄、窗口帧率与实机电机未重测。本轮记录约 366 MB，部分大文件在各试验的 `signals.tar.zst` 内，重复复验的相同逐帧数据已移除。
- 下一条复现命令为 `./build/traybot road --headless --controller mpc21 --stabilization recovery --terrain route --target-mps 1.2 --side both --relief-mm 20 --length-m 6 --grade-deg 12 --out run/recheck-default-route`。可参考 [三档对照](../../Torque.md#复验)。后续建议联合优化车身纠偏和托盘支点加速度补偿，同时保留整套原始清单及常规路线的球距评估。

## 提交前复测与数据清理 · 2026-12-20

在独立目录中从 Git 暂存区取出源码，用 `TB_COMPILE_JOBS=5 bash restore.sh --gui` 重新下载依赖并构建。无窗口版通过 88/88，桌面版通过 91/91。进入 `TrayBot-C/` 后设置 `PYTHONPATH="$PWD/tools"`，运行 `python -m unittest -v test_design` 和 `python -m unittest discover -v -s tests -p '*.py'`，分别通过 8/8 和 39/39。`sha256sum -c reference/baseline.sha256` 核对了全部 14 个只读基线文件。

本轮用已保存的逐场结果重算三档统计，另选代表性试验重新仿真。没有再跑全部 7,857 场。日志在本机仓库根目录的 `logs/publish-20261220/`。

- `python tools/torque_report.py run/d250-torque` 的输出与 `reference/d250-torque.json` 逐字节一致。用新构建重跑了 12 场底盘和扭矩试验。8 场通过，4 场复现原来的失败。两场深槽倾角越界，一场台阶试验倒地，另一场台阶试验跑到终点但球距超标。所有场次的模型、回放、终止原因、评分和球距都与原记录一致。
- 按[三档过槽示例](../../Torque.md#复验)重跑 12° 坡、20 mm 障碍、1.2 m/s、种子 0。三档的回放摘要与 `reference/d250-servo.tsv` 一致。省略车型和扭矩时用的是 D250，四轴连续上限为 8、8、4、4 N·m。该场球距峰值 35.84 mm，低于 100 mm，回放 16,000 帧无差异。
- 原车文档的 10 条路测和演示命令在无窗口模式下全部通过。D250 的 8° 演示和 `reference/sport` 的 90 秒驾驶指令也通过，后者球距峰值 19.08 mm。没有重测桌面帧率、实体手柄或实车。
- 从 GitHub 下载 `v2.0.0` 证据包，核对 SHA-256 后在独立目录恢复 11,999 个文件。原开发目录的 44 份历史回放与包内文件逐个比对一致，已清掉这些本地副本。需要回放时运行 `python3 tools/restore_reports.py`。网页、视频和逐场指标保留，`python3 tools/reproduce.py audit` 核对 10,476 场全部一致。
- 同时清掉了上述 12 场试验及其重复复验中可重建的逐帧文件。保留输入、配置、结果表和失败片段。将原车冲击试验完整压缩为 `run/v22-study.tar.zst`，逐项核对归档后移除展开的副本。手柄实录和早期归档校验通过。`run/` 实际占用从 2.42 GiB 降至 1.32 GiB。[恢复和校验方法](../../Restore.md#v21-诊断与本地归档)可查到保留内容。

下次可以先复测这条路线，对照车身俯仰、托盘跟踪误差和球距的峰值时刻。

~~~bash
./build/traybot road --headless --controller mpc21 --stabilization recovery \
  --terrain route --target-mps 1.2 --side both --relief-mm 20 --length-m 6 \
  --grade-deg 12 --out run/recheck-default-route
./build/traybot replay --run run/recheck-default-route --verify --out run/recheck-default-verify
~~~
