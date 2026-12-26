# V7.5 平地与道路结果汇总

**平地保留 V7.5.3，开发道路保留 F，另留 D、E 做逐场对照。** F 在两档步长下都保住了 D 和 E 在 48 场开发道路上通过的全部场次。换到 96 条新道路，F 与 E 通过数相同，各有一场对方没过。到这里结束 V7.5 的单种子实验。没有改默认控制器，未做三种子、公开 352 场或最终 240 场验收。

## 每次改动带来了什么

D250，单轮 8 N·m，云台每轴 4 N·m。以下都是仿真，使用同一份[开发清单](../reference/rl-v7/transitions/plan.jsonl.gz)的后 48 场。每格先列通过数，再列跑完全程的场数。积分步长改变时控制与传感时钟不变。

| 版本 | 1 ms 通过 / 完赛 | 0.5 ms 通过 / 完赛 | 这份结果回答的问题 |
|---|---:|---:|---|
| [7.5.2 原始 EMA](../reference/rl-v753/roads/scores.tsv) | 25 / 34 | 26 / 36 | 保留训练直接输出的对照 |
| [7.5.3 驻车标定](archive/v75/V753.md) | 27 / 36 | 29 / 37 | 训练后标定能否保住平地并压低驻车漂移 |
| [C 全网续训并标定](archive/v75/V75C.md) | 24 / 35 | 24 / 34 | 地形训练 6,000 万步后反而丢场，十构型驻车也退步 |
| [D 冻结主干](archive/v75/V75D.md) | 30 / 38 | 30 / 38 | 只学习新增观测的映射，保住巡航精度 |
| [E 并行残差](archive/v75/V75E.md) | 30 / 41 | 30 / 41 | 多跑完三场，救两场又丢两场 |
| [F 冻结 D 和 E 后融合](archive/v75/V75F.md) | **32 / 41** | **32 / 41** | 在相同的传感历史上，按冲击和主动转向切换，开发组无旧场次失分 |

早期的[关节系和世界系云台对照](archive/v75/V75.md)、[跟速与稳球权重调整](archive/v75/V751.md)、[训练后期稳定性](archive/v75/V752.md)解释了平地基线的来历。7.5.3 的驻车成绩包含一次离线标定。C 从未标定的 EMA 起步，D 和 E 各自从 7.5.3 起步。F 复用两个冻结策略和手工切换逻辑，没有再训练 PPO。D 和 E 各有一份训练结果，不能当成 F 的两次独立重复。

## 给下一版留下的三条检查

1. **跟速与稳球要在同一批道路比较。** 主步长 28 条共同通过道路，D、E、F 的平均球距 RMS 分别为 9.91、13.73、10.30 mm，速度 MAE 分别为 0.01645、0.02321、0.01505 m/s。F 相对 D 跟速略好，球距多 0.39 mm。[逐组数据](../reference/rl-v75f/f4/matched.tsv)
2. **受推后要能追上车速。** F 在开发组四次纵向冲量都跟速超标。追加组 045 的后推使 F 和 D 的速度 MAE 都达到 0.1162 m/s，E 为 0.0936 m/s。追加组两档各过 64、63 场，F 相对 D 多过 3、2 场，没丢 D 通过项。速度扰动组相对 E 还丢了 6 次。[逐场变化](../reference/rl-v75f/f4/changes.tsv)
3. **手柄急转和连续驾驶单独看。** F 平地 69/69、标准档 20/20、18 种构型驻车均过。运动档虽能跑完，仍为 0/4。飞智记录在平地跑满 127.92 秒，驾驶场约 19 秒碰框。这里是[历史指令回放](../reference/rl-v75f/f4/pad.tsv)，没有新做实体试驾。

## 从仓库恢复

在 `TrayBot-C/` 执行。第一条命令只检查文件，涵盖 720 份 V7.5 归档，以及开发道路、手柄清单和三份输入记录。第二组命令只组装冻结权重和核对清单，需先按[训练环境自检](Training.md#v3-训练环境自检)和[扩展模块构建](archive/v3/ResidualPPO.md#复测)准备环境。

~~~bash
sha256sum -c --quiet reference/v75-archive.sha256
~~~

~~~bash
set -e
export PYTHONPATH=build-rl:rl:tools PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
u=$(mktemp -d run/check75-XXXXXXXX)
python rl/v75f_verify.py "$u/check" freeze >"$u/freeze.log" 2>&1
cmp "$u/check/config.json" reference/rl-v75f/f3/config.json
cmp "$u/check/roads.jsonl" reference/rl-v75f/f3/roads.jsonl
~~~

F 的权重由 [D](../reference/rl-v75d/config.json) 和 [E](../reference/rl-v75e/e4/config.json) 组装，运行时还要指定 `features=3939`。F2 和 F3 的权重字节相同，切换逻辑不同。完整命令见 [F 复测](archive/v75/V75F.md#从冻结文件复测)。收尾时已重新仿真原速和变速两组，核对逐场记录和汇总。追加 96 场只重算归档表，种子 710000000～710000095 已揭晓。

[本机工作目录的恢复办法](archive/LocalData.md#v75-local)只供查阅原始日志。仓库复测不用还原历史 `run/` 路径。
