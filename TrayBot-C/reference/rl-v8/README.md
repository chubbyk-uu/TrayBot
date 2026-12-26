# V8 底盘实验档案

先看[复核报告](../../docs/V8-Chassis.md)。这是 D250 固定球开发对照，每组一颗种子。自由球复测只接入 V7.6 组合托盘。两套正式模型只取末批 EMA。

| 想核对什么 | 文件或目录 |
|---|---|
| 两套正式权重 | [PPO](ppo/ema.npy)、[均匀 SAC](sac/ema.npy)，各 67,714 个 float32 参数 |
| 预检、更新频率和探索标定 | [preflight](preflight/) |
| SAC 满难度初期检查 | [short](short/)，这些批次包含在正式预算内 |
| CUDA 图恢复问题与复核 | [restore](restore/)，`local.sha256` 是本机现场文件的摘要 |
| 训练成本、课程和曲线 | [PPO](ppo/)、[SAC](sac/) 中的 `run.json`、`time.tsv`、`course.jsonl.gz`、`updates.tsv.gz`、`coverage.tsv` |
| 128 秒驻车复查 | 各组 `worst.tsv.gz` 汇总每次抽检中漂移最大的一辆车。`worst.npy.gz` 的列名见 `worst-fields.txt`。tick 从零开始，每拍 20 ms |
| 两种预算的对应权重 | [budgets.tsv](budgets/budgets.tsv)，`sac-9200` 仅作为相同耗时的进度记录 |
| 各模型全部逐场结果 | [eval](eval/)，`flat` 为固定球平地及专项，`roads` 为水平和随动固定球道路，`free` 为组合托盘，`slope` 为分段坡道，`inputs.json` 含权重摘要、托盘摘要和固定 30 场编号 |
| 配对得失和分组 | [pairs](pairs/)，`matches` 中正一为 SAC 独有通过，负一为 PPO 独有通过。`cohorts` 中 `survival` 按同一路段先结束的一拍截断，`complete` 为共同完赛，`passed` 为共同通过 |
| 复测一致性 | [verify](verify/) 来自独立的第二次复测。下方命令直接核对第一份逐场数据 |
| 自由球关键片段 | [traces](traces/) 保留 1 ms 下两辆短杆车的高速转向、驾驶场、沟槽 005 和台阶 015。每份 npz 包含 10 ms 间隔的 `trace` 和最后 500 ms 的 `last`，列顺序见 [v76tray_eval.py](../../rl/v76tray_eval.py) |

表格是制表符分隔的 UTF-8 文件。`half=False` 对应 1 ms，`True` 对应 0.5 ms。缺项留空。表格保存了失败和无完整评分窗口的场次。模型名称的数字表示已完成批数。约 2.8 GiB 的完整 SAC 恢复点只在实验机保留，换机复测使用上面的归档权重即可。

在本目录核对文件和独立重放的摘要，完整闭环复测见[复核命令](../../docs/V8-Chassis.md#复核命令)。

~~~bash
sha256sum --quiet -c SHA256SUMS
for m in ppo-9750 sac-9750 sac-9200; do
  (cd "eval/$m" && sha256sum --quiet -c "../../verify/$m.match")
done
(cd pairs && sha256sum --quiet -c ../verify/pairs.match)
~~~
