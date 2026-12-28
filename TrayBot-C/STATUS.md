# TrayBot 当前进度

**2026 年 12 月 28 日，两轮 D250 仿真阶段总结。** 推荐试驾 [V2.2 MPC 和分层 SAC](docs/D250-Milestone.md)。本阶段止于两轮车。轮足开发尚未启动。

[快速上手](../README.md) · [驾驶与回放](docs/Driving.md) · [各版算法对比](Roadmap.md) · [原始交接](docs/archive/status/README.md)

[v3.0.0 发布页](https://github.com/chubbyk-uu/TrayBot/releases/tag/v3.0.0)提供 38 秒同场视频、SAC 底盘和托盘权重以及复核资料。[四组演示](reference/d250-demo/README.md)共 8 次仿真，在干净目录重新构建后复跑，回放文件逐字节一致。

## 现在用哪一版

| 用途 | 入口 | 版本 |
|---|---|---|
| 转向跟随和盘心精度 | `drive --controller mpc22-448` | [世界系横滚解耦](docs/V22-WorldRoll.md)，双轴关节目标 ±25°。另有 [FAST](docs/V22-Fast.md) |
| 连续操纵和横坡换边 | `drive --controller sac-drive` | [底盘 r4-200](docs/RL1-Chassis.md) 和 [托盘 RL-2R3-700](docs/RL2-Tray.md) |
| 标准道路基线 | `road --controller mpc21 --stabilization recovery` | [V2.1](docs/V21.md) |
| 不指定控制器 | `classical` | 仍为 V1 |

D250 每轮 8 N·m，云台每轴 4 N·m。驾驶场 800 场自由球，以 1 ms / 0.5 ms 复核。MPC 跑满 756 / 752，SAC 跑满 773 / 772。若还要求球峰 ≤100 mm，两者分别为 731 / 728 和 734 / 729。SAC 的主要收益在横坡换边。共同跑满场次里，MPC 的球距和偏航误差更小。

## 复核与交接

从 `TrayBot-C/` 运行。第一组只读归档，第二组重放运动档输入。脚本依次测试 `mpc22-448` 和 `sac-drive`。

~~~bash
(cd reference/rl1-chassis && sha256sum --quiet -c SHA256SUMS)
(cd reference/rl2-tray && sha256sum --quiet -c SHA256SUMS)
python3 tools/d250_summary.py

mkdir -p run
out=$(mktemp -d run/d250-check-XXXXXXXX)
for car in mpc22-448 sac-drive; do
  ./build/traybot drive --hardware d250 --controller "$car" --drive-profile sport \
    --headless --inputs reference/sport --duration-s 90 --out "$out/$car"
  ./build/traybot replay --run "$out/$car" --verify --out "$out/check-$car"
  cmp "$out/$car/replay.bin" "$out/check-$car/rerun/replay.bin"
done
~~~

- **文档。** [首页](../README.md)先列两台试驾车，再按版本查方法。[路线图](Roadmap.md)集中列出公开路测成绩。7 份交接和 13 份中间报告已按专题[归档](docs/archive/README.md)。[项目约定](../AGENTS.md)已精简，具体步骤见[按改动验证](README.md#按改动验证)、[同场复测](docs/Testing.md#怎样比较两版控制器)和[实验交接](docs/Restore.md#实验记录与交接)。
- **复现资料。** [托盘归档](reference/rl2-tray/README.md)补齐 RL-2R 第 150 批微调起点、预热表与 700 批更新。微调种子为 `2146000000`。源码包补齐 `rl/`。原生帮助与实际加载的第 700 批一致。未更改默认控制器、已部署权重和判分规则。
- **验证。** 无窗口 129 项、桌面 133 项、Python 工具 53 项和学习控制 31 项通过。上述两次运动档复测各 90,000 帧，重新积分记录逐字节一致。800 场、189 场和公开 352 场采用已归档的逐场数据复算。`reference/` 中 93 份 SHA256SUMS 的 2,383 项校验均通过。
- **本机数据。** [历史断点、回放池与遥测](docs/archive/LocalData.md)共 386 个路径，分四包解压校验。整理后项目约 19.8 GiB，减少约 27.8 GiB。原始手柄指令和逐场表保留。
- **仍需注意。** 最终 SAC 在 5 条原场地实录中有 3 条倾角越界，运动档专项 3/4，双步长 M3 为 29/30、28/30。开环输入相同，走线会分开。下一次优先用实体手柄在仿真驾驶场比较两车，记录实际走线和球速。新一轮独立盲测、多训练种子与实物测试均未做。
- **旧报告恢复。** [V1/V2 发布包校验清单](docs/archive/TrayBot-V1-V2.sha256)移入历史档案，内容与 v2.0.0 一致。用新路径在独立目录恢复并校验 11,999 项，源码包解压校验及 Python 工具 53 项通过。
- **SAC 选模复核。** 补齐 [RL-2R3](docs/RL2-Tray.md) 第 400、650 批托盘和 6 份逐场表。两份权重均保持第 150 批驻车分支逐位不变。第 400 批与训练脚本保存的小样本最优权重一致。试驾仍使用第 700 批。
