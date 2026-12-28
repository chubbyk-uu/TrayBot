# 驾驶场 SAC 托盘归档

原生 `sac-drive` 使用 [RL-1 底盘](../rl1-chassis/ema.npy) 和 [RL-2R3 第 700 批托盘](ema-rl2r3-0700.npy)。[实验报告](../../docs/RL2-Tray.md)解释了训练、选模与复测方法。

| 文件 | 用途 |
|---|---|
| `ema-0150.npy` | 早期 RL-2R 第 150 批，RL-2R3 的微调起点 |
| `ema-0200.npy`、`reports.tsv`、`summary_*.tsv` | 早期 RL-2R 的试驾版、训练抽检和历史汇总 |
| `preheat_rl2r3.tsv`、`updates_rl2r3.jsonl.gz`、`reports_rl2r3.tsv` | RL-2R3 的预热、700 批更新和每 50 批抽检 |
| `arena800_*` | 驾驶场，含 5 条实录和 72 场横坡换边 |
| `legacy185_*`、`legacy189_*` | 早期专项和开发回归。189 场比 185 场多 4 条运动档 |
| `public352_*` | 公开道路回归，按常规、挑战、边界分别计分 |

选表时请核对文件名里的版本和步长。当前版本用 `r4+rl2r3-700`，老版用 `r4+rl2r-200`。从 `TrayBot-C/` 校验两套文件。

~~~bash
(cd reference/rl1-chassis && sha256sum --quiet -c SHA256SUMS)
(cd reference/rl2-tray && sha256sum --quiet -c SHA256SUMS)
~~~
