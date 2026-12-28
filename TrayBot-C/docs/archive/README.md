# 实验与开发档案

查某一版为什么改、哪一步失败，可以从下面的实验报告入手。要找某天用过的种子、命令和本机数据位置，查[历次交接](status/README.md)。历史报告按实验当时的设置写成，文中的命令仍以 `TrayBot-C/` 为工作目录。

[当前进度](../../STATUS.md) · [开发机数据恢复](LocalData.md) · [V1 与 V2 发布包校验清单](TrayBot-V1-V2.sha256) · [原车平地验收](v1-flat.md) · [原车 MPC 验收](v2-flat.md) · [V4 六方对照](../V4-E6.md) · [V7.5 小结](../V75-Summary.md) · [V7.6 验收](../V76-Accept.md)

## 两轮车最后一轮驾驶场试验

看最终版本先读[里程碑](../D250-Milestone.md)。下面按问题找当时的记录，文中保留的“当前”和“下一步”只对应该轮试验。

| 问题 | 试验记录 |
|---|---|
| 摇杆实录为什么会丢场 | [三车对照](drive/Drive-Baseline.md) · [课程漏项与分轴分析](drive/Drive-Audit.md) |
| 横坡与单轮冲击时，球为什么会甩到另一侧 | [横滚](drive/Drive-Roll.md) · [控制机制](drive/Drive-Mechanisms.md) · [回摆与反打](drive/Drive-Lookahead.md) |
| MPC 改过哪些地方 | [前七次对照](drive/V22.md) · [448](../V22-WorldRoll.md) · [FAST](../V22-Fast.md) |
| 学习策略怎么选底盘和托盘 | [同扰动选底盘](drive/RL0-Chassis.md) · [底盘微调](../RL1-Chassis.md) · [旧托盘到 RL-2R2](drive/RL2R.md) · [RL-2R3](../RL2-Tray.md) |

## V8 同课程比较与坡停诊断

- [训练设计](../V8-Plan.md) · [接口、训练课程与回放参数](v8/SAC-Design.md) · [预检、短训与计时](v8/Chassis-Checks.md)
- [底盘对照](../V8-Chassis.md) · [修正版 SAC](../V8-2R.md) · [中间检查点](../V8-Selection.md) · [停车微调](../V8-Stop.md) · [长时回报诊断](v8/V8-R3.md)
- [首轮托盘](../V8-Tray.md) · [驻车选模](v8/V8-Tray-Review.md) · [第一次飞智复核](v8/V8-Pad.md)

## 代码审核

[2026 年 12 月 21 日原始审核](ReviewReport.md) · [第一轮修复与整车复测](../ReviewFixes.md) · [按原问题编号查处理结果](../AuditFollowup.md)

## 早期实验计划

[V4 接口](v4/plan-interface.md) · [V4 模仿学习](v4/plan-imitation.md) · [V4 强化学习与验收](v4/plan-ppo.md) · [V4.1 实驾](v4/plan-manual.md) · [V5 至 V7 路线设计](Algorithms.md)

## V3 给原控制器加力矩修正

- [V3 第一轮残差 PPO](v3/ResidualPPO.md)
- [V3 第二轮 · 直行时两轮为什么会先后落地](v3/ResidualSymmetry.md)
- [V3-C 残差 PPO 开发与验收方案](v3/V3-C.md)
- [V3-C 小规模训练结果](v3/V3-C-results.md)

## V4 从模仿驾驶到独立控制

- [E0 把四路力矩保持 5 ms，车和球会怎样？](v4/V4-E0.md)
- [E1 独立学生接口与决策频率](v4/V4-E1.md)
- [E2 学生只靠模仿能开多远？](v4/V4-E2.md)
- [E2.1 删掉上一拍力矩，车能开得更稳吗？](v4/V4-E21.md)
- [E2.2 记住偏航误差，能让车过槽后回正吗？](v4/V4-E22.md)
- [E2.5 学生开车时，V2.1 能教它什么？](v4/V4-E25.md)
- [E2.5-C 第一轮纠错训练](v4/V4-E25C.md)
- [E2.5-D 车停下以后，球为什么还在动？](v4/V4-E25D.md)
- [E2.5-E 第二轮纠错后，车能回正了，停车却更抖](v4/V4-E25E.md)
- [E2.5-F 抑制每拍反向的力矩](v4/V4-E25F.md)
- [E2.5-G 入障后还差多少](v4/V4-E25G.md)
- [E3 探索噪声与价值预测](v4/V4-E3.md)
- [E4 端到端 PPO 微调](v4/V4-E4.md)

## V7 从零学会站立、行驶和转弯

- [V7-0 单电机伺服与采样](v7/V7-0.md)
- [V7 Phase A 从零学会站立和稳球](v7/V7-A.md)
- [V7 从站立到行驶](v7/V7-BC.md)
- [V7.1 从随机初始化训练全网络](v7/V71.md)
- [V7.2 分开学习平衡和转向](v7/V72.md)
- [V7.3 各轮按实测转速给增量](v7/V73.md)
- [V7.4 平地驾驶与稳球](v7/V74.md)
- [V7.4-B 加速和制动时如何稳球](v7/V74B.md)

## V7.5 用机身姿态稳定托盘，再上路

- [V7.5 世界系云台与大球距罚分](v75/V75.md)
- [V7.5.1 跟速、稳球和驻车的取舍](v75/V751.md)
- [V7.5.2 · 训练后期的稳定性](v75/V752.md)
- [V7.5.3 · 驻车标定与双步长复测](v75/V753.md)
- [V7.5-C · 单种子地形训练](v75/V75C.md)
- [V7.5-D · 采样速度与过障恢复](v75/V75D.md)
- [V7.5-E · 冻结平地策略，学习过障修正](v75/V75E.md)
- [V7.5-F 双策略融合](v75/V75F.md)

## V7.6 分开训练底盘和托盘

- [分层方案](v76/V76-Plan.md) · [纯 PPO 自检](v76/V76-Pure-Checks.md) · [自由球续训和联合微调](v76/V76-Free.md)
- [V7.6-0 固定球模型与双策略接口](v76/V76-0.md)
- [V7.6-1a 固定球练底盘](v76/V761.md)
- [V7.6-1b 底盘上路](v76/V761B.md)
- [V7.6-1c 固定球底盘的跟速和受推恢复](v76/V761C.md)
- [V7.6-R 从随机权重重练固定球底盘](v76/V76R.md)
- [V7.6-S 固定球底盘](v76/V76S.md)
- [V7.6-T 分开训练纵向和横向反馈](v76/V76T.md)
- [V7.6-V 用已到达的传感器区分阻力和瞬间推力](v76/V76V.md)
- [V7.6-Y 底盘转向与恢复](v76/V76Y.md)
- [V7.6 Pure 1a 固定球平地训练](v76/V76-Pure-1a.md)
- [V7.6 Pure 1b 固定球道路训练](v76/V76-Pure-1b.md)
- [V7.6 Pure 1b-R 固定球道路复核](v76/V76-Pure-1b-R.md)
- [V7.6 Pure 1b-Res 冻结平地底盘后，残差学到了什么](v76/V76-Pure-1b-Res.md)
- [2a-R 只缩小驻车时的探索噪声，能消除慢摆吗？](v76/V76-Tray-R.md)
- [V7.6 Pure 2-Joint 单阶段托盘实验](v76/V76-Tray-Joint.md)
