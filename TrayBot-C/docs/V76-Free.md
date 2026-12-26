# 冻结底盘后，托盘能从道路训练中学到什么？

[原版 2a](V76-Tray.md) 的自由球道路通过 31/48，完赛 41 场。[2a-R](V76-Tray-R.md) 驻车多过了十种构型，但共同通过的 30 场道路球距 RMS 逐场升高。本次以原版 2a 末批 EMA 续训，保留两版对照。原版仅有 5/18 构型通过驻车，带着这个问题做道路实验，正式门槛不变。

把 48 条开发道路与同底盘固定球随动盘逐场配对，双步长都只有两项得失。自由球救回沟槽 005，台阶 015 的球距峰值却超出 100 mm。10 场自由球完赛失分里有 9 场速度超标，固定球随动盘在这 9 场也速度超标。托盘反作用能改变底盘运动，单练托盘能否补足跟速仍要看实测。

## 先核对起点

使用 D250、自由球、原指令和原评分。复跑 2a 双步长的水平目标、末批 EMA、原始末批，共 1,158 行评分与归档逐字节相同。冻结的底盘为联合课程第 9,750 批 EMA，托盘为原版 2a 第 3,200 批 EMA。两份文件均核对 SHA-256。训练中不读开发轨迹、公开清单或盲测清单。

用独立流 9 的满难度 240 个初态，固定噪声抽样，分别看首局前 16 秒。原版末批使用的俯仰、横滚探索标准差为 0.0239914、0.0352823。下表是仿真短测，每组只有 6 路纯驻车。道路包括单项、组合和驾驶场。各行相同的 122 路入段数不保证具体条目相同。

| 续训探索倍率 | 驻车目标变化超过 0.004 rad | 道路提前结束 / 132 | 入段 | 道路平均球距 RMS，mm |
|---|---:|---:|---:|---:|
| 关探索 | 12.9% | 18 | 122 | 16.73 |
| 1/2 | 76.1% | 17 | 122 | 16.80 |
| 1 | 92.7% | 19 | 122 | 17.21 |

选择全局半幅起步，两轴继续独立学习，不沿用 2a-R 的驻车五倍收缩。短测只能说明初始扰动，不能预言收敛。初次 51 批短测按平地初始学习率的 1/3 设峰值，解冻首批只接受两步就触发驾驶组 KL 回退。按探索幅度同比缩小学习率，峰值取 1.67e-5。两次预检都不向正式训练传入参数或优化器。

## 2b 固定预算与判读

- 训练种子 1663000000，课程流 0，1,700 批，每批 48 路各 128 拍。每 50 批换场并截断，前 50 批只预热新 Critic。第 51 批起托盘学习率从峰值的 1/3 升至第 100 批的峰值，随后线性降至峰值的 1/8。底盘无探索、无梯度。保持 2a 网络、奖励、传感和执行器时序，关探索取末批 EMA。
- 沿用七类道路配额，难度从 0.4 起，第 501 批起满难度。平地脚本每种动作每周期留三路做 2.95～3.15 m/s 高速行驶，十种构型轮换，转向正反交替。保留另三路原有速度抽样。额外八种驻车构型只复测。记录尝试、入段、恢复窗口、提前结束和实际更新。
- 同时看两档步长。期望道路至少 32/48、完赛至少 41 场、固定 30 场球距 RMS 低于 8 mm，另看运动档和飞智驾驶场。研究目标与正式通过分开记。保持原 69 场、站立 24、标准档 20、再起步 6、受推回位 2、18 构型驻车门槛。只要原有平地动作或标准档丢场、出现新增明显失稳或道路整体明显退步，就先停下定位。保留驻车未过的事实。没有明显退步再做等预算对照。

## 复现

在 TrayBot-C 目录使用 traybot 环境和已有的 build-rl。长命令分别记录日志。

~~~bash
export PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export CUBLAS_WORKSPACE_CONFIG=:4096:8
d=$(mktemp -d run/v76-road-tray-XXXXXXXX)
p=reference/rl-v76/pure
python rl/v76tray_eval.py "$p/tray-flat" "$d/baseline" > "$d/baseline.log" 2>&1
cmp <(gzip -cd "$p/tray-flat/scores.tsv.gz") "$d/baseline/scores.tsv"
python rl/v76free_probe.py "$d/probe.tsv" > "$d/probe.log" 2>&1
python -m unittest -v rl/test_v76joint.py rl/test_v76pure*.py rl/test_v76tray.py rl/test_v76free.py > "$d/rltest.log" 2>&1
python -u rl/v76free_train.py "$d/preflight" --smoke > "$d/preflight.log" 2>&1
python -u rl/v76free_train.py "$d/road" > "$d/road.log" 2>&1
python rl/v76tray_eval.py "$d/road/batch-1700" "$d/road-final" > "$d/road-final.log" 2>&1
~~~

### 同场对照

[V2.1 的 234 行原始成绩](../reference/rl-v76/pure/free-mpc.tsv)用 E6 原生入口重跑 69 个平地动作和 48 条开发道路。两档的种子、得失、终止原因、球距与三项跟踪误差均已和上次运行核对。固定 30 场取原版 2a 和 V7.5-F 都通过的道路，不随新结果改变。单场 RMS 先按实际轨迹计算，再对各场等权平均。全体完赛与全体通过另列，提前终止的道路仍计入总数。

~~~bash
python rl/v76free_eval.py "$d/mpc.tsv" --mpc > "$d/mpc.log" 2>&1
cmp "$d/mpc.tsv" "$p/free-mpc.tsv"
python rl/v76tray_pairs.py "$d/F" > "$d/F.log" 2>&1
python rl/v76tray_pairs.py "$d/F" --source "$d/road/batch-1700" --scores "$d/road-final/scores.tsv" --out "$d/road-F" > "$d/road-F.log" 2>&1
~~~

联合组用 `v76free_eval.py --joint` 读取配套底盘，禁止误用原冻结底盘。过程诊断加 `--screen`，仅测 1 ms 的 193 场 EMA，不参与权重选择。全量保留两个步长、EMA 和原始末批。正式放行看 `gates.tsv`，其中驻车覆盖 18 种构型。旧表的 `proceed` 只查 830 mm 主项与平地动作。
