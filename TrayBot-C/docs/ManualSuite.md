# 连续驾驶回归 manual-1

[之前的实驾](ManualDrive.md)出现约 1 Hz 的大幅摇摆。为了判断失稳是否也会出现在别的指令下，另设一套驾驶回归。原 E6 和 V5 的道路成绩、标准和模型不变。

## 手柄里的低频摇摆从哪来

同一段 60 秒 Xbox 实录、同一份 bounded-1249002 权重，只把手柄入口的球状态估计改回训练和 E6 使用的版本，球距 RMS 从 50.98 降到 3.39 mm，峰值从 190.27 降到 12.86 mm。最差 4 秒的 0.5～3 Hz 关节角 RMS 从 20.16° 降到 2.12°。积分步长减半后，球距峰值从 161.43 降到 12.36 mm。两种配置的原生记录都能逐字节重算。

![同一段操作的俯仰和球距](../reference/manual-1/stick.png)

启动手柄时，原生程序把增强估计开关绑在了 mpc21 上。DAgger 没有运行 MPC，也就漏掉了托盘 IMU 在两帧光幕间的运动补偿，滤波过程噪声系数也从 0.0005 变成了 0.002。修复只给 DAgger 恢复这套估计，模型仍独立给出四路力矩。新记录写入 ball_estimator，旧记录缺少这个字段时按原路径复算。首次试驾的问题足以由估计器差异解释。这里没有分开测量运动补偿和过程噪声各自的贡献。

V2.1 过去就直接接收原始指令，再由 Classical::shape 每 10 ms 按加速度和加加速度整形。运动档还有速度相关的转弯保护。V4 原有入口使用同一套基础整形，没有复制额外保护。这次没有调整任何一版的指令处理。[去掉 V4 整形的独立对照](../reference/manual-1/ablation.tsv)中，基础估计在 4.973 秒碰框，恢复增强估计后能跑满，但球距峰值仍达 104.18 mm。原实录的 V2.1 峰值为 6.82 mm。

## 开跑前固定的测试和判据

[24 场输入清单](../reference/manual-1/plan.jsonl)包含 20 场标准档和 4 场运动档，分档统计。每场都跑 1 ms 和 0.5 ms，两档步长共用相同传感、执行器和控制时钟。D250、830 mm、固定质量，单轮 8 N·m、云台每轴 4 N·m。

- 标准档保留 60 秒 Xbox 驾驶场实录。平地增加反复起停、前进倒车交替、持续转向换向、随机混合各 4 场，每场 32 秒。另有 2 场 128 秒随机连续驾驶和 1 场 128 秒零指令驻车。各场内部不复位。
- 运动档保留原有 90 秒 sport 实录和 3 场 32 秒随机混合。合成指令独立生成，末尾留 6 秒停车。新清单用于回归和诊断，不作为独立盲测。
- 在 100 Hz 边界只取届时已到达的最后一条摇杆输入。所有算法拿到同一份原始指令。V1、V2、V2.1、V3-D 和 V5 按自己的手动驾驶路径运行，V2.1 只在原有 Classical::shape 中整形。V4 沿用试驾适配器。没有给控制器增加额外平滑或限速。

单独计算每场驾驶是否合格。必须跑满，球距 RMS ≤30 mm、峰值 ≤100 mm，全程速度和偏航角速度 MAE 均 ≤0.10，末秒绝对车速均值 ≤0.05 m/s。跟踪对照取同档位速度、加速度和加加速度约束下的公共因果参考，独立于控制器和传感状态，不含运动档的额外转向保护。原始输入的误差同时列在 raw_v 和 raw_w。后者包含摇杆阶跃的物理响应时间。驻车另列净位移，速度合格不代表没有漂移。提前终止计失败，未完成的末秒停车留空。

记录 1 kHz 关节角和实发力矩。按 4 秒 Hann 窗、1 秒步距，含最后一窗，减均值后分 0～0.5、0.5～3、3～30、30～100、100～500 Hz 五段。表内 angle0～4 为最差窗口及轴的角度 RMS（度），torque0～4 为对应频带最差力矩 RMS（N·m）。不到 4 秒用实际长度，不到 1 秒空缺。转弯和加速本身会令托盘倾斜，频谱用于排查，不能仅凭频带能量判定自激振荡。

## 复测

在 TrayBot-C 目录使用 traybot 环境，按 [E6 构建说明](V4-E6.md)准备 build-rl。eval 复现首次试驾的估计器配置，aligned 将 V4 换回训练和 E6 使用的球状态估计器，其余控制器无需重跑。两张逐场表按 arm、case、half 对齐。脚本每次检查原始输入哈希。

```bash
export PYTHONPATH="$PWD/build-rl:$PWD/rl:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
z=$(mktemp -d run/manual-XXXXXXXX)
python rl/test_manual.py >"$z/test.log" 2>&1
python rl/manual.py eval "$z/all" >"$z/all.log" 2>&1
python rl/manual.py aligned "$z/aligned" >"$z/aligned.log" 2>&1
python rl/manual_diag.py "$z/diag" >"$z/diag.log" 2>&1
python rl/manual_diag.py "$z/sport-diag" --sport >"$z/sport-diag.log" 2>&1
python rl/manual_plot.py "$z/stick.png" >"$z/plot.log" 2>&1
./build/traybot drive --headless --controller dagger --terrain arena --inputs reference/drive-dagger --duration-s 60 --out "$z/fixed" >"$z/fixed.log" 2>&1
./build/traybot replay --verify --run "$z/fixed" --out "$z/replay-new" >"$z/verify.log" 2>&1
```
