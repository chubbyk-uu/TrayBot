# V3-C 小规模训练结果

**继续用 V2.1。** 三组策略都能跑完 16 条标准混合路。只有单独训练轮端的第 16 次更新在开发集多过一场，换到另外 96 场，这项收益没有重现。按[开工前的约定](V3-C.md)，本轮停在 C3，保留新随机集和原清单供后续验收。

## 哪个方案值得继续

三组各训练 48 次，每次 24 局。使用同一组 1,152 个训练工况，表中的检查点关闭探索后重新仿真。开发集 48 场与标准混合路 16 场都保持原来的 16 秒任务和评分窗口。固定短局用另外 48 个训练工况复测回报，不能用来报告整车通过率。

| 方案 | 开发集通过 | 开发集提前结束 | 标准混合路平均球距 RMS | 固定短局平均回报 |
|---|---:|---:|---:|---:|
| V2.1 | 26 | 7 | 4.552 mm | 39.55 |
| [四路力矩，第 16 次](../../../reference/rl-v3c/torque-0016.npz) | 26 | 8 | 4.623 mm | 41.11 |
| [轮矩加云台目标角，第 48 次](../../../reference/rl-v3c/trim-0048.npz) | 26 | 7 | 4.918 mm | 41.10 |
| [只训练轮端，第 16 次](../../../reference/rl-v3c/wheels-0016.npz) | 27 | 7 | 4.651 mm | 39.53 |
| 四路力矩第 16 次，复测时关掉云台修正 | 26 | 8 | 4.403 mm | 39.57 |

[第 16、32、48 次更新的完整对照](../../../reference/rl-v3c/screen.tsv)保留了另外几组结果。表中最后一行和上一行使用不同权重。前者训练时同时修正四个通道，只在复测时让云台完全交回 V2.1。后者从训练开始就只允许两轮输出修正。

- **第 1 场双轮台阶。** V2.1 跑完但速度和球距超标。四路力矩版只留轮端修正仍碰框，只留云台修正时能跑完，球距峰值从 177.09 降至 155.13 mm。改用云台目标角后，第 32 和 48 次更新不再增加碰框，但混合路的球距 RMS 升高。
- **第 31 场粗糙路。** 只训练轮端的第 16 次更新把速度 MAE 从 0.1098 降至 0.0857 m/s，球距峰值从 43.28 降至 38.67 mm，进障速度从 2.451 变为 2.449 m/s。其余 47 场没有改变通过状态。共同通过的 26 场平均球距 RMS 却从 3.839 升至 4.085 mm。
- **把轮端上限从 2 降至 1 N·m。** 使用上述两种只输出轮端修正的权重再跑一遍。开发集分别通过 26 和 27 场，但都提前结束 8 场。混合路平均球距 RMS 分别为 4.610 和 4.629 mm。简单减小幅度仍有代价。

额外开发集种子为 81022。V2.1、[四路训练后只留轮端](../../../reference/rl-v3c/torque-0016-wheels-only-extra.tsv)和[只训练轮端](../../../reference/rl-v3c/wheels-0016-extra.tsv)逐场通过状态完全相同，均为 62/96。两份候选都让 14 号沟槽从碰框变成跑完，但峰值仍超过 170 mm，速度误差超过 0.14 m/s。8 号混合路从碰框变为倾角越界。后续要研究过障后如何更快恢复车速，同时把球接回盘心。这两组开发集都已看过，不能再作独立验证。

## 执行器是否收到修正

[执行器](../../../src/experiment.cpp)在每个电机节拍对基础请求限幅，加入修正后再次按相同转速降额。未改动的通道保留原始请求，避免改变原来的饱和统计。用上轮 237 号台阶和一条带 2 ms 云台滞后的混合路检查，1 ms 和 0.5 ms 两种步长合计 48,000 步，零残差的请求、限幅、实发力矩和状态逐步复现了 V2.1。

在上轮 117 号台阶给轮端固定方向的测试偏置。反向时，原始请求超出可用力矩 0.8 N·m 以上的 591 个单轮采样点中，有 200 个处在高速降额区，实测最大减矩 0.578 N·m。同向时 796 个采样点都被上限挡住。两次固定偏置试验均因倾角越界失败。

关闭探索后，只训练轮端的第 16 次更新在开发集过障时，四路实际力矩修正合计 RMS 为 0.05185 N·m，无外力冲量的平地直行段为 0.00666 N·m。统计时在同一状态下固定上次实发力矩和当前转速，比较有无直接力矩修正的执行器输出。目标角方案的云台修正单位为 rad，经过内环间接起效，不能据此力矩差判断目标角是否起作用。

## 实际训练配置

- 训练种子 20261223，难度 0.9，100 Hz，每次使用 6 帧。Actor 只读取估计、指令、编码器和控制器自己的请求。用固定物理尺度归一化，同类左右通道比例相同。[策略](../../../rl/actor_c.hpp)按最近 6 帧的速度误差、车身角速度、竖直比力和球位估计连续减弱平稳时的动作。没有按路型或时间开关控制。
- 轮端修正每轮最多 2 N·m。云台选每轴 0.5 N·m、目标角 0.02 rad 或不加修正。角度修正从下一次 500 Hz 内环更新起生效，保留原有角度、角速率和加速度限制。零修正时保留原控制路径。
- [训练网络](../../../rl/ppo_c.py)使用镜像对称的 128 × 128 Actor、256 × 256 Critic。额外的 24 个量只供 Critic 使用。价值目标除以 10，使用 Huber 损失，梯度范数上限 0.5。运行奖励在每秒 0 到 6 分之间，包含球距、球速、姿态、车速、偏航和动作代价。另扣峰值增量，提前失败扣 50，存活至结束加 2，覆盖完整路段或完成平地任务再加 3。
- 每 12 场有 9 场从台阶、沟槽、凹坑、粗糙和混合路中轮换，其余覆盖转弯、上下坡和起伏路。短局 7 秒，把起步等待从 2 秒减到 0.1 秒，保留原加速曲线。入障到出障占仿真时间约 21.5%，上一轮是 8.4%。短局不作通过判定，完整停车检查留在 16 秒评估中。

## 并行与复测

本机 i7-13700F 在 WSL 中可用 24 个逻辑处理器。每个原生工作线程独立跑一局，收齐当批样本再交 RTX 5080 更新 PPO。用同一权重、24 个工况和固定探索噪声测三次，12 线程的采样中位耗时为 2.16 秒，24 线程为 1.42 秒，吞吐提高约 52%。每次全部样本和指标都一致。首组用 12 线程，后两组用 24 线程，48 次更新累计分别耗时 112.38、73.52 和 75.27 秒。GPU 在仿真采样期间不持续运算。

先按[训练构建说明](ResidualPPO.md#复测)准备环境和 `build-rl`，在 `TrayBot-C/` 下执行。以下命令复测三份已保存的权重，第一份和第三份分别对应两种轮端修正来源。

~~~bash
conda activate traybot
unset LD_LIBRARY_PATH
export PYTHONPATH="$PWD/build-rl:$PWD/rl" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p run
z=$(mktemp -d run/v3c-XXXXXXXX)
ref=reference/rl-v3c
python rl/screen_c.py --actor "$ref/torque-0016.npz" "$ref/trim-0048.npz" "$ref/wheels-0016.npz" --out "$z/screen"
python rl/diagnose_c.py --actor "$ref/torque-0016.npz" --split dev --seed 81021 --index 1 --out "$z/step1"
python rl/benchmark.py --actor "$ref/torque-0016.npz"
python rl/evaluate.py --actor "$ref/wheels-0016.npz" --split routes --out "$z/routes"
cmp "$z/routes/pairs-0.tsv" "$ref/wheels-0016-routes.tsv"
~~~

复测额外 96 场时，只禁用四路策略的云台修正，保留原有 V2.1 云台控制。

~~~bash
python - "$z" <<'PY'
from dataclasses import replace
from pathlib import Path
import sys
from batch_c import PolicyC
w = PolicyC.load("reference/rl-v3c/torque-0016.npz")
replace(w, caps=(2., 2., 0., 0.)).save(Path(sys.argv[1])/"wheelsonly.npz")
PY
python rl/evaluate.py --jobs 24 --split dev --seed 81022 --count 96 \
  --actor "$z/wheelsonly.npz" "$ref/wheels-0016.npz" --out "$z/extra"
~~~

本页记录的是提交 `c441594` 的训练结果。后续 [V3-C2](../../V3-C2.md) 修正了奖励量纲和禁用通道，改变了训练参数与保存间隔。复现本页训练和固定短局的旧回报需使用该提交。当前版本仍能用旧权重复测闭环指标。

下面是原版从头训练和分通道复测的命令。训练输出保留工况、失败记录、权重、更新日志和 TensorBoard 事件。

~~~bash
python rl/train_c.py --jobs 12 --out "$z/torque"
python rl/train_c.py --trim --jobs 24 --out "$z/trim"
python rl/train_c.py --gimbal 0 --jobs 24 --out "$z/wheels"
for group in torque trim wheels; do
  python rl/screen_c.py --actor "$z/$group/actor-"{0016,0032,0048}.npz --out "$z/$group-dev"
done
python rl/screen_c.py --ablate --actor "$z/torque/actor-0016.npz" "$z/trim/actor-0016.npz" --out "$z/ablation"
~~~
