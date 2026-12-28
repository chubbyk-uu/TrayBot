# TrayBot 文档目录

[先跑一趟](../../README.md) · [各版算法怎么选](../Roadmap.md) · [最新验收](V76-Accept.md) · [当前进度](../STATUS.md)

## 使用和复现

| 我想做什么 | 去哪里看 |
|---|---|
| 换一台机器从头搭建，恢复数据或处理 WSL 问题 | [安装与恢复](Restore.md) · [Mesa 补丁](../tools/patches/README.md) |
| 自己编译，跑机械校核和接口测试 | [工程手册](../README.md) |
| 用手柄、键盘或 ROS 2 驾驶，调视角 | [驾驶指南](Driving.md) · [车道与起点](V21.md#车道与难度) |
| 看 MPC 主控审查、横向预测和跟手性对照 | [V2.2](V22.md) · [448 与 FAST](V22-Fast.md) |
| 看 V2.1 优化顺序、强化学习何时值得重训、怎样判断进步 | [手柄驾驶优化计划](Drive-Plan.md) |
| 用实录对照摇杆跟手性、坡肩和连续单轮冲击 | [三套控制器实测](Drive-Baseline.md) · [驾驶场课程与验收](Drive-Suite.md) · [分轴诊断](Drive-Audit.md) |
| 看手柄慢在哪、车身回正时为何仍甩球、哪些保护介入了 | [V2.1 控制机制诊断](Drive-Mechanisms.md) |
| 查横坡和连续台阶上快速恢复何时介入、横滚力矩是否截限 | [横滚专项复核](Drive-Roll.md) |
| 测一条路、查失败原因、重放或导出视频 | [测试与回放](Testing.md) · [路面参数](Roads.md) |
| 比较同一路况下不同算法的表现 | [352 场公开清单](Course.md) · [六方对照](V4-E6.md) · [分项表](../reference/rl-e6/Tables.md) |
| 复核学习策略和训练速度 | [训练环境](Training.md) · [采样与 GPU](TrainingSpeed.md) |

## 车和球怎么互相影响

- **机械结构**　[设计图与光幕](../TrayBot-Design.md) · [机构动画](../TrayBot-Axes.gif) · [轮径与离地间隙](Chassis.md) · [扭矩与托盘响应](Torque.md)
- **控制和时序**　[运行方案](../Runtime.md) · [模型预测控制](MPC.md) · [传感器、复位与回放修复](ReviewFixes.md) · [复查与补测](AuditFollowup.md)
- **越障**　[单轮离地怎么判断](WheelContact.md) · [冲击后怎样恢复](ImpactStudy.md) · [轮端分配和托盘前馈](WheelAllocation.md)
- **手动驾驶**　[首次试驾的摆动](ManualDrive.md) · [连续驾驶复测](ManualSuite.md) · [驻车微抖](V41-Idle.md) · [动态峰值](V41-Corner.md) · [光幕故障](V41-Fault.md)

## 按版本查结果

| 版本 | 问题 | 主要报告 |
|---|---|---|
| V1～V2.2 | 经典反馈、预测控制和冲击恢复各自解决了什么 | [原车验收](Validation.md) · [V2.1](V21.md) · [V2.2 试验](V22.md) · [横滚解耦 448（主版）](V22-WorldRoll.md) · [FAST 快响应档](V22-Fast.md) · [D250 同场比较](Course.md) |
| V3 | 在 MPC 上叠加学习到的力矩修正有用吗 | [奖励和动作](V3-C2.md) · [何时介入](V3-D.md) |
| V4、V4.1 | 模仿专家后，策略能独立驾驶吗 | [实验方案](V4-Plan.md) · [PPO 微调](V4-E4B.md) · [六方对照](V4-E6.md) · [手柄训练](V41.md) · [两种策略复测](V41-Dual.md) |
| V5 | 让学习策略调整 MPC 会更好吗 | [接口与频率](V5-E0.md) · [训练和结果](V5.md) |
| V6、V6.1 | 让神经网络接替 MPC，能省多少计算 | [第一轮](V6.md) · [扩大训练后的复测](V61.md) |
| V7～V7.5 | 只保留电机伺服，能从零学会开车吗 | [实验方案](V7-Plan.md) · [最初三颗种子](V7-7.md) · [世界系云台和地形训练](V75-Summary.md) |
| V7.6 | 分开训练底盘和托盘，能兼顾行驶和停车吗 | [训练方案](V76-Pure.md) · [底盘](V76-Joint.md) · [自由球](V76-Free.md) · [驻车](V76-Tray-Split.md) · [最终验收](V76-Accept.md) |
| V8-0～4 | 同一套课程里，SAC 能比 PPO 更快学会跟速和坡停吗 | [方案](V8-Plan.md) · [原版对照](V8-Chassis.md) · [修正版 SAC 的跟速与坡停](V8-2R.md) · [96 个检查点和早停复盘](V8-Selection.md) · [停车微调与振荡](V8-Stop.md) · [长期信用分配验证](V8-R3.md) · [双分支 SAC 托盘](V8-Tray.md) · [驻车和运动档怎么评](V8-Tray-Review.md) · [飞智手柄与坡道转向](V8-Pad.md) · [逐场数据](../reference/rl-v82r/) |

## 查早期记录

[原始任务](../PROMPT.md)记录了 V1 的交付要求。[实验档案](archive/README.md)收录中间结果和没采用的方案。[历次交接](archive/status/README.md)保留实际命令、种子和失败记录。仓库的[开发约定](../../AGENTS.md)说明如何保留实验记录。早期实验用过原车和旧传感器时序，复现时请先核对[车型与参数](Restore.md#在新机器上复测-d250)。

## 下一轮实验

V2.2 手柄驾驶优化（主版 `mpc22-448`，可选 `mpc22-fast`）与纯 SAC 驾驶场单线整车（[RL-0](RL0-Chassis.md) · [RL-1 底盘 `r4-200`](RL1-Chassis.md) · [RL-2R 托盘](RL2-Tray.md)）均已完成双步长全量开发验收。下一步待本地实体手柄试驾后，再按[驾驶计划](Drive-Plan.md)推进同底盘算法对照、多种子扩展与[统一验收](FutureAlgorithms.md#统一验收)。
