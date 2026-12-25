# V7.6 底盘联合课程

Pure 1a 在平地跟速和驻车上做得很好，却只通过了 29/48 条固定球开发道路。后面三轮练道路的版本最高只到 30/48。单独检查发现，上坡开始后的 0.4 秒内 1a 跟得上，之后就持续欠速。长沟和单轮台阶还会让车头偏离行驶方向。旧课程里的高速单轮锐边沟槽最长 175 mm，开发场中两条失败的沟槽长 222 和 263 mm。混合路训练坡度最高 10°，开发场超过了 14°。

## 这次怎么练

一个底盘网络从第一批同时练平地与道路。沿用 [Pure](V76-Pure.md) 的 134 维观测、两层 256×128 网络、镜像、奖励、50 Hz 决策、500 Hz 伺服和原始驾驶输入。球固定在盘心，云台可动。随机初始化与 1a 逐字节核对。全程不载入训练后的策略，不使用教师、手写补偿、残差或事后校零。台阶失载和入坡时刻只用于离线检查。

每批 48 路各 128 拍，换组前连续跑 50 批，24 线程采样，GPU 更新。共 195 组，9,750 批，59,904,000 拍。流 0，初始化种子 1660000000，场地种子 1690000000～1690009359。第 2,251 批起满难度。平地和道路从头到尾共享优化器与价值网络。

| 每组通道 | 练习内容 |
|---|---|
| 12 路驻车 | 128 秒长停、正反推、延迟推、起步前推、重新启停 |
| 9 路脚本 | 持续保留高速转弯、直行和急停，另有变速、倒车、S 弯及四种盘面动作 |
| 7 路连续驾驶 | 标准与运动档，原始轴和物理单位命令分开走。每三组有一路改为打乱布局的驾驶场 |
| 8 路坡道 | 直通上坡与下坡、两路混合路、一路 40 秒坡停。专门保留中速陡坡直通，难度升到 16° |
| 8 路障碍 | 台阶、沟槽、凹坑、起伏与粗糙路。沟长扩展到 100～300 mm，深度上限仍为 50 mm。交叉取两侧、速度、尺寸与摆盘 |
| 4 路扰动 | 正常行驶与纵推配对，另有纵横向推力和按复位轮换摩擦的低附着通道 |

从近处小障碍、缓坡和轻推起步。每次换组保留截断前的价值引导。学习率从 2e-4 线性降至 2.5e-5。探索采用 1b-R 的动作前缩放和 0.010 下界。为避免冷启动噪声长期干扰巡航，轮端可学习标准差的上界从第 1,500 到 8,000 批按对数线性从 0.19、0.28 降至 0.045、0.065。只在批次采样前调整，批内新旧概率比沿用同一动作前缩放，KL 上限仍为 0.005。

## 预先约定的判断方法

每 500 批和末批检查平地、驻车、开发道路和事件恢复。第 100、250 批另看平地起步情况。成绩取第 9,750 批 EMA，同时报原始末批。计分保留原始输入、道路和时间窗。另看实际入坡后 0～0.4、0.4～1.2、1.2～1.6 秒跟速，单轮失载后 400 ms 偏航与 1.5 秒横移，单列未到达和提前终止。

两个步长均须四组摆盘各 69/69、驻车 18/18、再起步 6/6、标准档 20/20、水平盘高速十车速度 MAE ≤0.020 m/s。道路水平与随动盘各要求通过 ≥31/48、完赛 ≥40/48。全部达标才进入自由球。无论结果如何都复核运动档、极限转向、坡停、冲量和实录回放。独立盲测和公开清单不参与。与旧版比较时，课程覆盖、顺序及探索计划一起变了，不能单独归因给训练顺序。

## 复现

在 TrayBot-C 目录激活 traybot 环境，使用已编译的 build-rl。

~~~bash
export PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export CUBLAS_WORKSPACE_CONFIG=:4096:8
d=$(mktemp -d run/v76joint-XXXXXXXX)
python -m unittest -v rl/test_v76joint.py rl/test_v76pure*.py > "$d/rlcheck.log" 2>&1
python rl/v76pure_train.py "$d/smoke" --joint --smoke > "$d/smoke.log" 2>&1
python -u rl/v76pure_train.py "$d/train" --joint > "$d/train.log" 2>&1
~~~

### 独立检查点复测

下列命令只读取已写完的权重，训练时可以并行运行。未入坡或失载后过早终止时，对应分段留空，不用零误差填充。坡道用车轴越过路段起点对齐。冲击诊断用 3.5 秒后首次单轮法向力低于 1 N 对齐，记录偏航率积分的绝对值和相对事件起点的横移。它只表示失载时间，是否到达障碍另列。原计分一律按项目的固定时间窗。

~~~bash
for n in $(seq 500 500 9500); do
    p=$(printf '%s/train/batch-%04d' "$d" "$n")
    python rl/v76joint_eval.py "$p/ema.npy" "$p/development" --workers 6 >> "$d/monitor.log" 2>&1
done
a=reference/rl-v76/pure
python rl/v76joint_eval.py "$a/flat/ema.npy" "$d/diag-base" > "$d/diag.log" 2>&1
python rl/v76joint_eval.py "$a/flat/ema.npy" "$d/grid-base.tsv" --grid >> "$d/diag.log" 2>&1
~~~

长坡 80 条是开发诊断集。五档高度、两种质量模式、1.25 和 1.55 m/s、6°/10°/13°/16° 交叉，8 m 长，种子 1685620000～1685620079。该组不再作为盲测。

### 末批复核与归档

确认前面 19 个开发检查点均已完成，旧对照文件的 SHA256SUMS 仍一致。复测过程中不使用中途检查点替换末批。归档脚本核对每组课程重建、各任务拍数、物理失败数、分组 KL、初始概率比和权重来源。与 1a、1b-R、1b-Res、V2.1 逐场核对原始种子和指令，再统计共同通过项。

~~~bash
p="$d/train/batch-9750"
python rl/v76pure_road.py "$p/ema.npy" "$d/joint-roads" > "$d/joint-roads.log" 2>&1
python rl/v76pure_eval.py "$p" "$d/final" --full > "$d/final.log" 2>&1
python rl/v76pure_road.py "$p/raw.npy" "$d/raw-roads" > "$d/raw-roads.log" 2>&1
python rl/v76pure_road.py "$p/ema.npy" "$d/extra" --mode extras > "$d/extra.log" 2>&1
python rl/v76joint_report.py "$d" "$d/archive" > "$d/summary.log" 2>&1
(cd "$d/archive" && sha256sum -c --quiet SHA256SUMS)
~~~

### 锐边相位敏感性

补充检查沿用开工前研究的两条沟槽与一条台阶。按指令速度乘以 0、2、…、18 ms 改变原起点，左右侧各测一遍，保留原始几何、速度和评分。标称位移只用来改变接触相位，实际接触时刻仍由动力学决定。每个控制器的 6 条原始记录要和原评测表核对一致。此项为开发诊断，不参与训练、放行和模型选择。

~~~bash
python rl/v76joint_phase.py "$d/phase-a.tsv" "$a/road/1a-scores.tsv.gz" --weights "$a/flat/ema.npy" > "$d/phase-a.log" 2>&1
python rl/v76joint_phase.py "$d/phase-mpc.tsv" "$a/road-res/mpc-fixed.tsv" > "$d/phase-mpc.log" 2>&1
python rl/v76joint_phase.py "$d/phase-joint.tsv" "$d/joint-roads/roads.tsv" --weights "$p/ema.npy" > "$d/phase-joint.log" 2>&1
~~~

### 同一副车只改质量模式标记

第 7,000 批在 18 构型驻车中只有 6 场通过。为区分立柱惯量差异和策略对模式标记的依赖，另取 D250 两种模式对应的立柱长度恰好都为 330 mm 的高度。此时盘高 875 mm，立柱都是 2.2 kg。用 geometry.assemble 核对全部零件的质量、位置和尺寸。两个试验使用同一初态和随机种子，另在理想锁存观测上只改变模式位，记录共模轮速增量。该高度仅作诊断，不加入正式驻车成绩。

~~~bash
python rl/v76joint_park.py "$d/equal.tsv" "$a/flat/ema.npy" "$d/train/batch-7000/ema.npy" "$p/ema.npy" > "$d/equal.log" 2>&1
~~~
