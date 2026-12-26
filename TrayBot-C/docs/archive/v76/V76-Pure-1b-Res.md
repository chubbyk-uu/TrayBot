# V7.6 Pure 1b-Res　冻结平地底盘后，残差学到了什么

**驻车保住了，高速跟速变差，开发道路没有稳定新增通过。保留 1a，暂停进入自由球阶段。** 1 ms 水平盘下，残差让沟槽 017 从提前终止变为完赛，偏航误差仍超标。原先能过的 29 场没有丢，但这些场次的平均速度误差从 0.0165 涨到了 0.0343 m/s。

这次还补了固定球、同摆盘的 V2.1 轮端对照。水平盘上 MPC 轮端通过 37/48，比两版 PPO 多 8 场。共同通过的 29 场里，[1a](V76-Pure-1a.md) 的跟速、偏航和停车误差都比 MPC 轮端小。这提醒我们，扩大可应对的路况和提高常规路面精度要分别看。

## 末批复测

D250 仿真，固定球，单训练种子。按[训练前约定](../../V76-Pure.md#1b-res冻结平地策略单独训练道路残差)只用第 3,250 批 EMA 判断，前面的检查点仅用于观察。每格两个值依次为 1 ms 和 0.5 ms。

| 项目 | 1a | [1b-R](V76-Pure-1b-R.md) | 1b-Res | 要求 |
|---|---:|---:|---:|---:|
| 水平盘通过，每档 48 场 | 29 / 29 | 30 / 29 | 29 / 29 | ≥31 |
| 水平盘完赛 | 38 / 38 | 39 / 39 | 39 / 40 | ≥40 |
| 随动盘通过，每档 48 场 | 29 / 29 | 29 / 30 | 29 / 30 | ≥31 |
| 随动盘完赛 | 38 / 38 | 39 / 39 | 38 / 39 | ≥40 |
| 四种摆盘平地各 69 场 | 69 / 69 | 69 / 69 | 69 / 69 | 全过 |
| 水平盘 3 m/s 十车平均速度 MAE，m/s | 0.01670 / 0.01670 | 0.01902 / 0.01922 | 0.03100 / 0.03095 | ≤0.020 |
| 128 秒驻车，18 构型 | 18 / 18 | 10 / 11 | 18 / 18 | 全过 |
| 最大驻车净位移，mm | 2.80 / 2.52 | 24.82 / 23.42 | 2.80 / 2.52 | <10 |

[平地与驾驶表](../../../reference/rl-v76/pure/road-res/flat.tsv)里，四种摆盘各含 30 场直行及转弯、13 场急停、26 场双向 S 弯。逐车速度门槛为 0.10 m/s，另有更严的十车平均精度要求，所以存在逐车全过、仍未放行的情况。原始末批权重的十车误差为 0.03112 / 0.03107 m/s，也未达标。没有回选权重、补偿轮速、事后校零或调整评分。

![训练期间道路通过、完赛、驻车和高速跟速](../../../reference/rl-v76/pure/road-res/curves.png)

## 同一台车，同样的摆盘，差距在哪

[对照程序](../../../rl/v761.cpp)在独立评测入口运行 V2.1 的 Predictive + recovery，使用它的左右轮请求。两组云台都跟踪相同的外部目标，水平盘为零，随动盘按指令的加速度和转弯变化。两者共用 500 Hz 世界系云台伺服、1 kHz 公共执行器、D250 的 8/4 N·m 限制、原传感器时序、固定球物理和评分。各自保留原轮端控制周期和控制器可用观测。MPC 未参与训练。这个实验只回答固定球底盘的表现，不能替代完整 V2.1 与自由球 PPO 的横评。

[四组对照](../../../reference/rl-v76/pure/road-res/mpc-fixed.tsv)中，MPC 轮端水平盘通过 37 / 37，随动盘 36 / 35，都完赛 41 场。下表限定在 1 ms 水平盘三者共同通过的同一批 29 场，另列 4 场纵推。数值为逐场 MAE 的算术平均。

| 控制方式 | 跟速 m/s | 偏航 rad/s | 末秒停车 m/s | 另测纵推 m/s |
|---|---:|---:|---:|---:|
| MPC 轮端 | 0.02203 | 0.01650 | 0.00455 | 0.23372 |
| Pure 1a | 0.01647 | 0.01234 | 0.00080 | 0.18367 |
| Pure 1b-Res | 0.03425 | 0.01066 | 0.00035 | 0.20556 |

[与 MPC 逐场对照](../../../reference/rl-v76/pure/road-res/vs-mpc-fixed.tsv)中，1 ms 水平盘少通过的 8 场可以逐一解释。

- 上坡 006、018 和混合路 011、035、047 都跑满，速度 MAE 分别为 0.1450、0.1223、0.1673、0.1124、0.1482 m/s。五场都超过 0.10 m/s。
- 沟槽 005 倾角越界，台阶 015 触地。半步长下 015 虽跑满，仍未覆盖要求路段且偏航超标。
- 沟槽 017 水平盘两个步长都能跑满，偏航 MAE 为 0.1156 / 0.1149 rad/s。随动盘 1 ms 在 10.609 秒触地，0.5 ms 通过。这是[相对 1a](../../../reference/rl-v76/pure/road-res/paired.tsv)唯一新增通过，未获另一档步长支持。[相对 1b-R](../../../reference/rl-v76/pure/road-res/vs-1b-r.tsv)还丢了 1 ms 水平盘的混合路 035。

四场纵推三者都未通过。[撤掉外力重跑](../../../reference/rl-v76/pure/road-res/impulses.tsv)，1a 到残差版的速度 MAE 从 0.00694 涨到 0.03053 m/s。有推时前 200 ms 从 0.52856 降至 0.48850，接下来 600 ms 从 0.21005 升至 0.25395。最重的 045 有改善，其余三场退步。

## 为什么冻结了 1a，跟速还会变

核对初始权重、各检查点原始权重和 EMA，前 67,714 个底座参数逐值相同。零参考下残差和探索都没有作用，独立驻车与 1a 一致。但匀速时残差仍能改变轮速请求，继而改变底座下一拍看到的状态。冻结权重无法保证行驶轨迹不变。

在十构型直线巡航的第 6～11 秒，[逐拍检查](../../../reference/rl-v76/pure/road-res/residual.tsv.gz)显示两个分支在相互抵消。表中是共模轮速增量均值，单位 rad/s。全部 7,500 拍都未触发目标限幅。底座列是底座在残差版实际状态上的输出，已用 PyTorch 独立前向核对。它不等于单独运行 1a 的轨迹。轮速增量也不能直接换算成整车速度偏移。

| 目标车速 | 底座 | 残差 | 最终增量 |
|---|---:|---:|---:|
| 0.3 m/s | −0.36184 | +0.36209 | +0.00025 |
| 1.2 m/s | −0.50146 | +0.50333 | +0.00186 |
| 3.0 m/s | −0.53669 | +0.53938 | +0.00268 |

在 3 m/s 平地十车测试中，2～4.5 秒相对整形参考的速度 MAE 从 0.16672 升到 0.21431 m/s。正式 4.5～5.8 秒窗口的[有符号均差](../../../reference/rl-v76/pure/road-res/fast.tsv)为 −0.02632 m/s，4.8～5.8 秒为 −0.03128 m/s。后期已经出现系统性欠速。末秒停车时上表三档直行测试的残差都严格为零。

把开探索的训练与关探索复测分开看，1b-R 在 3,200 批策略更新中有 3,160 批减半，累计接受 7,988 次更新。1b-Res 有 74 批减半，接受 41,425 次，没有拒绝。分组 KL 最大 0.00499972，初始概率比最大误差 0.00001884。驻车组不再限制更新，道路通过率仍未提高。这一轮只能说明零参考门控和轻量二次罚分未能同时保住跟速和救车能力，不能推出纯 PPO 已到上限。

## 其他复核与成本

- [相邻速度](../../../reference/rl-v76/pure/road-res/neighbors.tsv.gz)使用 12 场原案例，各把速度改动 ±1%、±2%、±3%。水平盘从 24/72 提高到 27/72，两档新增都在沟槽 017 的 +2% 和混合路 035 的 ±1%。完赛从 55 / 55 增至 59 / 64。随动盘仍为 24/72，完赛从 55 / 55 增至 60 / 60。这些是开发诊断，不能当作独立盲测。
- 再起步 6/6，标准档 20/20，运动档 3/4。90 秒运动档记录跑满但停车失分。飞智实录在平地和驾驶场均跑完 127.92 秒，均为仿真回放。满转及相邻转向两档合计 960/960。
- [坡道停车](../../../reference/rl-v76/pure/road-res/1b-slopes.tsv.gz)另跑 160 场，后 24 秒始终留在坡段的有 128 场，与 1a 数量相同。6°、12° 上坡分别为 40/40、36/40，下坡分别为 36/40、16/40。留在坡面不等于停在原位，6° 上坡这 40 场的平均净移动仍有 1.48 m。
- 训练流 0，种子 1661000000。48 路，每批每路 128 拍，前 50 批仅预热 Critic。共 19,968,000 拍，记录 21,806 段，其中跑满 18,607，换场截断 958，物理终止 2,241。满难度下高速转弯脚本覆盖 10 种构型，纵推实际发生 1,280 次。24 个 CPU 工作线程采样，RTX 5080 更新。主循环用时 1,419.82 秒，采样 1,043.30 秒，更新 247.70 秒，其余包括换场及过程检查。训练期间另有评测和测试并行运行，用时不适合直接比较实现效率。
- [归档](../../../reference/rl-v76/pure/road-res/)沿用旧表格格式，目录内的 1b 指本次 1b-Res，1a 指冻结前的基线。raw 为未平均的末批。台阶 015、沟槽 017 等关键片段与首个训练失败一同保留。从归档重跑，296 行道路和 1,312 行平地及驾驶记录均与初次结果逐字节相同。未用公开 352 场和独立盲测。

## 复现

在 TrayBot-C 目录激活 traybot 环境，使用编译好的 build-rl。只看末批成绩时，用下面这组命令。第一条道路复测保留两个步长和两种摆盘，第二条同时复测原始权重和 EMA。

~~~bash
set -e
export PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export CUBLAS_WORKSPACE_CONFIG=:4096:8
a=reference/rl-v76/pure
d=$(mktemp -d run/v76res-XXXXXXXX)
(cd "$a/road-res" && sha256sum -c --quiet SHA256SUMS)
python rl/v76pure_road.py "$a/road-res/ema.npy" "$d/roads" > "$d/roads.log" 2>&1
python rl/v76pure_eval.py "$a/road-res" "$d/final" --full > "$d/final.log" 2>&1
cmp "$d/roads/summary.tsv" "$a/road-res/1b-roads.tsv"
cmp "$d/final/summary.tsv" "$a/road-res/flat.tsv"
~~~

从 1a 重训时保留上述环境变量和 `a`，另建目录。1a 逐场表取自已校验的归档。1a 道路重新运行并核对全部 296 行，1b-R 取归档。下列命令串行列出，实验时前八次道路检查与后续训练并行。

~~~bash
d=$(mktemp -d run/v76res-XXXXXXXX)
for dir in flat road road-r; do (cd "$a/$dir" && sha256sum -c --quiet SHA256SUMS); done
mkdir "$d/flat-check" "$d/old" "$d/base-extra"
cp "$a/flat/summary.tsv" "$d/flat-check/"
gzip -dc "$a/flat/scores.tsv.gz" > "$d/flat-check/scores.tsv"
python rl/v76pure_road.py "$a/flat/ema.npy" "$d/base" > "$d/base.log" 2>&1
gzip -dc "$a/road/1a-scores.tsv.gz" | cmp - "$d/base/roads.tsv"
for x in turns slopes; do
    gzip -dc "$a/road/1a-$x.tsv.gz" > "$d/base-extra/$x.tsv"
done
gzip -dc "$a/road-r/1b-scores.tsv.gz" > "$d/old/roads.tsv"
python rl/v76res_eval.py "$d" --mpc --workers 6 > "$d/mpc.log" 2>&1
python rl/v76res_eval.py "$d" --base-only --workers 4 > "$d/near-base.log" 2>&1
python -u rl/v76pure_train.py "$d/road" --road-from "$a/flat/ema.npy" --residual > "$d/train.log" 2>&1
for n in 0100 0250 0500 1000 1500 2000 2500 3000; do
    p="$d/road/batch-$n"
    python rl/v76pure_road.py "$p/ema.npy" "$p/development" --mode monitor --workers 6 >> "$d/development.log" 2>&1
done
p="$d/road/batch-3250"
python rl/v76pure_road.py "$p/ema.npy" "$d/roads" > "$d/roads.log" 2>&1
python rl/v76pure_eval.py "$p" "$d/final" --full > "$d/final.log" 2>&1
python rl/v76pure_road.py "$p/raw.npy" "$d/raw-roads" > "$d/raw.log" 2>&1
python rl/v76pure_road.py "$p/ema.npy" "$d/extra" --mode extras > "$d/extra.log" 2>&1
python rl/v76res_eval.py "$d" --workers 8 > "$d/near.log" 2>&1
python rl/v76pure_road_report.py "$d" "$d/results" > "$d/report.log" 2>&1
(cd "$d/results" && sha256sum -c --quiet SHA256SUMS)
~~~
