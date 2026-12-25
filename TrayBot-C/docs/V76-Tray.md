# V7.6 纯 PPO 自由球托盘

[联合课程](V76-Joint.md)的固定球底盘已过线。这一阶段要看换成自由球后，托盘网络能否单靠传感器和当拍轮端增量把球留在盘心，同时保持底盘的跟速和驻车精度。训练与复测都使用 D250，50 Hz 两路决策、500 Hz 轮速和世界系云台伺服、1 kHz 公共执行器。无示范、无校零。

## 2a 训练前约定

冻结联合课程第 9,750 批 [EMA](../reference/rl-v76/pure/joint/ema.npy)，只接受该文件的 SHA-256。底盘不读球，不参与梯度，探索严格为零。托盘 200 维输入含当前决策给出的共模和差模增量，镜像后采样。两轴探索标准差初值 0.04、下界 0.002，KL 上限 0.01。只训练托盘和新建的 Critic。使用[已自检的奖励](../rl/v76pure_reward.py)，保留向外滚动、35 mm 外球距和锁存后平稳性代价。

- 训练流 0，种子 1662000000。48 路各 128 拍，3,200 批共 19,660,800 拍，每 50 批切场。第 751 批起满难度。学习率从 1e-4 线性降至 1.25e-5。只取末批 EMA 判定，并列末批原始权重。
- 第 100、250、500、其后每 500 批及末批，关探索复测流 9 同一批 240 路首发，最长看 16 秒。前 3 个检查点和末批另看低速起步。记录首次碰框、2/6/11/16 秒存活、实际转弯、受推和球距。超时截断和首次物理失败分开，重置后的成绩不补给首局。
- 放行按[原双步长条件](V7-Plan.md#flat-gate)。69 场和 128 秒驻车逐项核对，3 m/s 十车逐场跟速和偏航都须小于 0.10。另查全部 18 构型、24 场站立抗扰、再起步、双档驾驶和实录。底盘固定球水平盘、自由球水平目标、自由球学习托盘三组同场。未通过就暂停，不回选、不加训。

## 短测与复现

在 TrayBot-C 目录激活 traybot 环境，按 README 编译 build-rl。独立 51 批短测跨越第 50 批截断，轮端噪声为零，托盘初始概率比最大误差 1.91e-6。短测权重、优化器和采样器都不会进入正式训练。两档步长的单测逐拍对齐手柄原始指令、整形参考、20 ms 保持中的指令变化、轮端增量、球距和复位。改变初始球位时首拍底盘观测与动作保持一致。

~~~bash
export PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export CUBLAS_WORKSPACE_CONFIG=:4096:8
d=$(mktemp -d run/v76tray-XXXXXXXX)
w=reference/rl-v76/pure/joint/ema.npy
python -m unittest -v rl/test_v76joint.py rl/test_v76pure*.py rl/test_v76tray.py > "$d/rltest.log" 2>&1
python -u rl/v76pure_train.py "$d/smoke" --tray-from "$w" --smoke > "$d/smoke.log" 2>&1
python -u rl/v76pure_train.py "$d/train" --tray-from "$w" > "$d/train.log" 2>&1
~~~
