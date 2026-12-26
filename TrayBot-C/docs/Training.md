# 训练环境与模型复核

查看结果、运行原生仿真和用手柄试驾都可以跳过训练环境。想先看数据，直接打开 [V4 六方对照表](../reference/rl-e6/Tables.md)或 [V7.6 同场验收](V76-Accept.md)。只核对最新归档的文件完整性，在 `TrayBot-C/` 下执行这一条即可。

~~~bash
(cd reference/rl-v76/pure/accept && sha256sum --quiet -c SHA256SUMS)
~~~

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
2. 冻结底盘后放开小球，分别看[原版行驶策略](V76-Tray.md)和[驻车分支](V76-Tray-Split.md)。[自由球对照](V76-Free.md)记录了道路续训和联合微调的得失。
3. [组合验收](V76-Accept.md)说明如何选定并封存权重。看通过数时也要对照提前终止、跟速和球距。已揭晓的清单只适合回归。

## 比较训练耗时

原生 MuJoCo 的物理推进在 CPU，神经网络更新可在 GPU。测量时分开列出采样和更新耗时，再看每秒拿到多少决策步、训练到同一水平花多久。早期的[吞吐对照](TrainingSpeed.md)与[地形采样试验](archive/v75/V75D.md)使用的决策频率和路况不同，不能直接按 GPU 占用率排名。
