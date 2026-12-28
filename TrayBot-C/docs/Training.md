# 训练环境与模型复核

[试驾](Driving.md)和[复算里程碑结果](D250-Milestone.md#复核数据)都可以跳过训练环境。从 `TrayBot-C/` 运行下列命令即可核对当前模型、历史 PPO 验收和驾驶场数据。

~~~bash
(cd reference/rl1-chassis && sha256sum --quiet -c SHA256SUMS)
(cd reference/rl2-tray && sha256sum --quiet -c SHA256SUMS)
(cd reference/rl-v76/pure/accept && sha256sum --quiet -c SHA256SUMS)
python3 tools/d250_summary.py
~~~

要重新仿真，先编译下方的训练扩展，再按[RL-2R3 的复测步骤](RL2-Tray.md#复测与复训)运行。需要追溯模型时，先查[归档文件说明](../reference/rl2-tray/README.md)和[V8 底盘选模](V8-Selection.md)。

## 选模与微调

**每种算法都要尽量把车开好、把球稳住。** 车要跟得上速度和转向指令，球要靠近盘心，停车后不能慢慢溜走或越抖越厉害。训练回报用来查问题，选模型看关掉探索后的闭环表现。

纯强化学习的第一份策略从随机初始化开始。之后可以从同一算法的中间模型继续练，也可以保留原模型，另开分支调整奖励、课程、探索、学习率或回放方法。允许沿用方案中已声明的传感器处理、执行器限制和底层伺服。专家示范、MPC 或 LQR 代驾、手写动作补偿和训练后手调权重或校零都不能计入纯强化学习成绩。不同算法组合使用时标明各部分来源。

### 怎样留住好模型

1. 开训前写清主攻的问题、必须保住的能力、开发工况、检查间隔、预算上限和早停条件。训练要覆盖对应任务，开发、公开和盲测的具体样本留在训练池外。只用开发集调参和选模。
2. 定期关探索复测，保留多份表现好的候选和末批记录。先查新增倾倒、碰框、持续振荡和驻车漂移，再看共同通过场次的稳球、跟速、偏航和停车。逐场列出救回和退步，不能只看净增几场。
3. 对照相邻检查点，复测关键工况的 1 ms 和 0.5 ms 两档步长。固定球底盘还要接上同一份托盘做自由球复测。连续多次没有实质改善或出现持续退步时，按约定早停。没有合格候选就说明缺口，保留原基线。
4. 分开报告**各算法选出的最佳稳定模型**和**相同预算下的成绩**。记录起点权重哈希、批号、种子、冻结范围、改动和选用理由。分列原训练、各分支追加的步数与耗时、验证开销及总投入。从同一份权重分出的多次试验共享训练起点，不能算作多颗独立起训的种子。

### 从哪里接着练

| 手头有什么 | 怎么继续 |
|---|---|
| 配方不变，保存了完整训练断点 | 恢复策略、价值网络、优化器、训练进度和随机流。SAC 还要恢复探索分布、目标网络、温度和经验池。核对恢复后的第一批。 |
| 只有策略权重，或准备改训练方法 | 从已验证的策略另开分支。先核对无探索时的动作和闭环表现，再标定探索、预热价值网络，记录哪些状态重新初始化。 |
| 修改奖励并准备复用经验 | 先用固定轨迹检查新奖励。能从已有记录准确重算奖励才复用旧经验，否则重新采样。检查价值估计适应新回报后再更新策略。 |

新训练定期保存完整断点，至少保留最近可恢复的现场和计划继续微调的候选。大经验池在本机轮换保存，清理前确认保留的断点可用。模型归档要区分可恢复训练的断点和仅供推理的权重。

## 准备 Python 和 GPU

先按[工程手册](../README.md#构建)安装原生编译依赖、MuJoCo 4.2.0，并[准备 Python 3.12 环境](../README.md#离线机械校核与绘图)。以下命令使用 `traybot` 环境，已验证的配置为 Linux x86_64 和 RTX 5080。安装[训练依赖](../requirements-rl.txt)曾增加约 5.6 GiB，下载时也要留出临时空间。

## V3 训练环境自检

这里借用 V3 的两组力矩对照检查训练环境，后续各版共用这套依赖。

在 `TrayBot-C/` 下执行。括号里的设置只对这几条命令生效，避免终端里自动加载的 ROS 包干扰检查。

~~~bash
conda activate traybot
(
  set -e
  unset PYTHONPATH LD_LIBRARY_PATH
  export PYTHONNOUSERSITE=1
  python -m pip install --no-cache-dir --only-binary=:all: -r requirements-rl.txt
  python -m pip check
  python tools/check_rl.py
)
~~~

自检先用合成数据在 GPU 上做 5 次 Adam 更新，核对 TensorBoard 读回的损失。随后在 `run/` 下临时编译 C++ 扩展，用同一个 D250 模型跑两份独立的 16 秒转弯仿真。一份直接运行 V2.1，另一份每 5 ms 接收一组额外力矩，叠加到 V2.1 的请求上再经过公共限幅。

四路残差全为零时，两份仿真的力矩请求、限幅结果、实发力矩、位置和速度应逐步相同。1 ms 步长检查 16,000 步，0.5 ms 检查 32,000 步。再给四个通道各加一个不同的值，检查差异是否在第 5 ms 按左轮、右轮、俯仰、横滚的顺序出现。脚本退出时清理临时构建和测试数据。这个检查不训练驾驶策略，也不改变原生程序的控制器。

## 编译训练扩展

下面的构建与普通的 `build/` 和 `build-ui/` 分开。建议在没有加载 ROS 环境的终端中执行。若 MuJoCo 装在别处，替换 `MUJOCO_ROOT`。

~~~bash
conda activate traybot
export MUJOCO_ROOT="$PWD/.deps/mujoco-4.2.0"
cmake -S . -B build-rl -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DTRAYBOT_RL=ON -DBUILD_TESTING=ON -DMUJOCO_ROOT="$MUJOCO_ROOT" \
  -DPython_EXECUTABLE="$(command -v python)" -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"
cmake --build build-rl --parallel 4
export PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
~~~

## 复核 V7.6

保持上一个终端的环境，运行下面的命令。它复测 2a 和 Split 各 117 个工况，每个工况都跑 1 ms、0.5 ms 两种步长，共 468 场。不会启动新训练，也不会再跑已经揭晓的盲测。

~~~bash
python rl/v76_accept.py check reference/rl-v76/pure/accept/freeze
~~~

要重跑行驶与驻车组合的公开道路、专项、手柄记录和时延测试，按[验收报告的复核步骤](V76-Accept.md#复核方法)另开实验目录。要弄清模型怎样训练，按以下顺序阅读。

1. [底盘](V76-Joint.md)在同一轮训练中练习平地和道路。训练底盘时小球固定在盘心，不能用这一步判断自由球表现。
2. 冻结底盘后放开小球，分别看[原版行驶策略](V76-Tray.md)和[驻车分支](V76-Tray-Split.md)。[自由球对照](archive/v76/V76-Free.md)记录了道路续训和联合微调的得失。
3. [组合验收](V76-Accept.md)说明如何选定并封存权重。看通过数时也要对照提前终止、跟速和球距。已揭晓的清单只适合回归。

## 比较训练耗时

原生 MuJoCo 的物理推进在 CPU，神经网络更新可在 GPU。测量时分开列出采样和更新耗时，再看每秒拿到多少决策步、训练到同一水平花多久。早期的[吞吐对照](TrainingSpeed.md)与[地形采样试验](archive/v75/V75D.md)使用的决策频率和路况不同，不能直接按 GPU 占用率排名。
