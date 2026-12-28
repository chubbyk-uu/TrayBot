# TrayBot 文档目录

[先跑一趟](../../README.md) · [各版算法怎么选](../Roadmap.md) · [两轮车里程碑](D250-Milestone.md) · [当前进度](../STATUS.md)

## 第一次看这个项目

- **想自己开车**，看[试驾与输入](Driving.md)。试 `mpc22-448` 和 `sac-drive`，建议先用同一档位和起点。
- **想知道哪台车表现更好**，看[800 场驾驶对照](D250-Milestone.md)和[公开道路分组表](../Roadmap.md#各版本在同一批道路上跑得怎样)。二者用的场地和判分窗口不同。
- **想复算或复训**，先看[权重对应表](../reference/rl2-tray/README.md)和[托盘复测命令](RL2-Tray.md#复测与复训)。仅复算现有成绩只需要 Python 标准库。

## 使用和复现

| 我想做什么 | 去哪里看 |
|---|---|
| 换一台机器从头搭建，恢复数据或处理 WSL 问题 | [安装与恢复](Restore.md) · [Mesa 补丁](../tools/patches/README.md) |
| 自己编译，按改动选择机械校核、接口测试或闭环复测 | [工程手册](../README.md) · [按改动验证](../README.md#按改动验证) |
| 用手柄、键盘或 ROS 2 驾驶，调视角 | [驾驶指南](Driving.md) · [车道与起点](V21.md#车道与难度) |
| 看 MPC 主控审查、横向预测和跟手性对照 | [V2.2](archive/drive/V22.md) · [448 与 FAST](V22-Fast.md) |
| 看两轮车驾驶场计划、实际完成范围和试驾注意事项 | [手柄驾驶优化计划](Drive-Plan.md) |
| 用实录对照摇杆跟手性、坡肩和连续单轮冲击 | [三套控制器实测](archive/drive/Drive-Baseline.md) · [驾驶场课程与验收](Drive-Suite.md) · [分轴诊断](archive/drive/Drive-Audit.md) |
| 看手柄慢在哪、车身回正时为何仍甩球、哪些保护介入了 | [V2.1 控制机制诊断](archive/drive/Drive-Mechanisms.md) |
| 查横坡和连续台阶上快速恢复何时介入、横滚力矩是否截限 | [横滚专项复核](archive/drive/Drive-Roll.md) |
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
| V1～V2.2 | 经典反馈、预测控制和冲击恢复各自解决了什么 | [原车验收](Validation.md) · [V2.1](V21.md) · [V2.2 试验](archive/drive/V22.md) · [横滚解耦 448（主版）](V22-WorldRoll.md) · [FAST 快响应档](V22-Fast.md) · [D250 同场比较](Course.md) |
| V3 | 在 MPC 上叠加学习到的力矩修正有用吗 | [奖励和动作](V3-C2.md) · [何时介入](V3-D.md) |
| V4、V4.1 | 模仿专家后，策略能独立驾驶吗 | [实验方案](V4-Plan.md) · [PPO 微调](V4-E4B.md) · [六方对照](V4-E6.md) · [手柄训练](V41.md) · [两种策略复测](V41-Dual.md) |
| V5 | 让学习策略调整 MPC 会更好吗 | [接口与频率](V5-E0.md) · [训练和结果](V5.md) |
| V6、V6.1 | 让神经网络接替 MPC，能省多少计算 | [第一轮](V6.md) · [扩大训练后的复测](V61.md) |
| V7～V7.5 | 只保留电机伺服，能从零学会开车吗 | [实验方案](V7-Plan.md) · [最初三颗种子](V7-7.md) · [世界系云台和地形训练](V75-Summary.md) |
| V7.6 | 分开训练底盘和托盘，能兼顾行驶和停车吗 | [训练方案](V76-Pure.md) · [底盘](V76-Joint.md) · [自由球](archive/v76/V76-Free.md) · [驻车](V76-Tray-Split.md) · [最终验收](V76-Accept.md) |
| V8 | 同课程的 PPO 与 SAC 怎么比，为什么会在坡上溜车 | [原方案](V8-Plan.md) · [同课程对照](V8-Chassis.md) · [修正版](V8-2R.md) · [检查点选择](V8-Selection.md) · [停车](V8-Stop.md) · [首轮托盘](V8-Tray.md) |
| 驾驶场 SAC | 换横坡时为什么要提前刹球 | [选底盘](archive/drive/RL0-Chassis.md) · [底盘 r4-200](RL1-Chassis.md) · [托盘 RL-2R3-700](RL2-Tray.md) · [整车复核](D250-Milestone.md) |

## 查早期记录

[原始任务](../PROMPT.md)记录了 V1 的交付要求。[实验档案](archive/README.md)收录中间结果和没采用的方案。[历次交接](archive/status/README.md)保留实际命令、种子和失败记录。续做前看[项目约定](../../AGENTS.md)和[实验记录与交接](Restore.md#实验记录与交接)。早期实验用过原车和旧传感器时序，复现时请先核对[车型与参数](Restore.md#在新机器上复测-d250)。

## 哪些还没做

[当前交接](../STATUS.md)列出未验证项。[后续实验与验收](FutureAlgorithms.md)说明怎样做独立对照。历史计划中提过的混合策略、扩种子和轮足方向不计入当前成果。
