# V7.6 Pure 1b-R　固定球道路复核

**高速跟速恢复到要求内，驻车退步，道路没有稳定新增通过。按约定停在 1b-R。** 保留 [1a](V76-Pure-1a.md) 作为平地基线。未冻结新底盘给托盘训练，未启动 2a。也没有追加训练、挑选中间权重、修改控制器或离线校零。

这次仍用 D250 固定球，单种子纯 PPO。从 1a 末批 EMA 开始，按[预先确定的方案](../../V76-Pure.md#1b-r一次固定预算的复核)同时改了四件事。降低驾驶探索并在零请求、低速时逐拍收缩，复位时轮换摩擦，增加高速脚本和坡停练习，解冻初期逐渐提高学习率。网络、奖励、伺服、动作和评分均不变。只能判断这组改动合起来的效果。这里的飞智结果是仿真回放，固定球结果不能用于判断自由球稳球能力。

## 末批关探索复测

每格的两个数依次为 1 ms 和 0.5 ms。道路通过数和完赛数按每种摆盘、每档步长分别判断。

| 项目 | 1a | [原 1b](V76-Pure-1b.md) | 1b-R | 放行条件 |
|---|---:|---:|---:|---|
| 水平盘道路通过，48 场 | 29 / 29 | 30 / 30 | 30 / 29 | ≥31 |
| 水平盘完赛 | 38 / 38 | 39 / 39 | 39 / 39 | ≥40 |
| 随动盘道路通过，48 场 | 29 / 29 | 29 / 29 | 29 / 30 | ≥31 |
| 随动盘完赛 | 38 / 38 | 40 / 40 | 39 / 39 | ≥40 |
| 四种摆盘平地，每组 69 场 | 69 / 69 | 69 / 69 | 69 / 69 | 全过 |
| 水平盘 3 m/s 十车速度 MAE，m/s | 0.01670 / 0.01670 | 0.03418 / 0.03433 | 0.01902 / 0.01922 | ≤0.020 |
| 128 秒驻车，18 构型 | 18 / 18 | 16 / 16 | 10 / 11 | 全过 |
| 最大净位移，mm | 2.80 / 2.52 | 12.01 / 11.98 | 24.82 / 23.42 | <10 |

[平地汇总](../../../reference/rl-v76/pure/road-r/flat.tsv)中，1b-R 两档再起步均为 6/6，标准档 20/20。原始末批权重的驻车都是 10/18，换掉 EMA 也过不了。下图只看过程，不用它选模型。

![固定球道路通过与完赛、驻车和高速误差](../../../reference/rl-v76/pure/road-r/curves.png)

## 道路差在哪

[相对 1a](../../../reference/rl-v76/pure/road-r/paired.tsv)，原来通过的 29 场在四组里全部保住。新增通过都对步长敏感。旧研究目标 35 场通过、42 场完赛和纵向冲量至少通过一场也都没有达到。

- 混合路 035 的水平盘速度 MAE 为 0.09818 / 0.11318 m/s，只有 1 ms 通过。随动盘两档都在 0.106 m/s 左右。
- 沟槽 017 从提前终止变为全部完赛。水平盘偏航 MAE 为 0.11316 / 0.11195 rad/s，随动盘为 0.10795 / 0.09721 rad/s，只有 0.5 ms 随动盘通过。
- [相对原 1b](../../../reference/rl-v76/pure/road-r/vs-1b.tsv)，半步长水平盘丢掉 035，半步长随动盘救回 017。台阶 015 随动盘两档都从完赛未通过退回倾角终止。

1 ms 水平盘的 18 场失分中，9 场倾角终止，分别是四条低附着粗糙路、四条台阶和一条沟槽。另 9 场完赛，四场纵推、两场上坡、两场混合路超出速度门槛，沟槽 017 超出偏航门槛。不能把所有未通过的道路归为同一个原因。

[与 1a 共同通过的 29 场](../../../reference/rl-v76/pure/road-r/shared.tsv)，1 ms 水平盘速度 MAE 从 0.01647 升至 0.02099 m/s，随动盘从 0.01562 升至 0.02122 m/s。两者都比原 1b 在这 29 场上的 0.03246 和 0.03279 m/s 更好。水平盘偏航 MAE 从 1a 的 0.01234 降到 0.01095 rad/s。

[四场纵向冲量](../../../reference/rl-v76/pure/road-r/impulses.tsv)在两档步长、两种摆盘下都是 0/4。以下是 1 ms 水平盘的均值，单位 m/s。第三行逐拍取有推和无推两条速度轨迹之差的绝对值再求均值。

| 4.5～5.8 秒 | 1a | 原 1b | 1b-R |
|---|---:|---:|---:|
| 无推速度 MAE | 0.00694 | 0.02777 | 0.02060 |
| 有推速度 MAE | 0.18367 | 0.20884 | 0.19239 |
| 两轨迹速度差 | 0.17873 | 0.19087 | 0.17532 |

1b-R 的扰动响应略有改善，无推时的跟速误差却仍大于 1a。即使最轻的 009 也有 0.1439 m/s，未到 0.10 m/s。

## 驻车为什么没守住

[训练中途复测](../../../reference/rl-v76/pure/road-r/screen.tsv)显示，第 500 批驻车 18/18，最大净位移 2.36 mm。第 1,000 批先是 980 和 1030 mm 等线密度车超线。到第 2,000 批只剩 7/18，最大 41.69 mm。末批 1 ms 的 8 场失分全部跑满 128 秒，集中在 830～1030 mm 等线密度车和 930～1030 mm 定质量车。末 24 秒俯仰标准差都小于 0.001°。

用[静止探针](../../../reference/rl-v76/pure/road-r/rest.tsv)固定车身状态和指令，只在轮编码器锁存位置附近改变 ±5 mm，查看网络输出。1030 mm 等线密度车停在原点时，网络仍会给出 0.771 rad/s 共模轮速增量。按局部斜率估算，向后偏移 23.97 mm 后输出才归零，仿真锁存后实际偏移 23.99 mm，从起点计为 24.82 mm。18 种构型的估算与实测锁存后位移幅值最多相差 0.031 mm。证据支持驻车平衡位置随构型偏移。没有改权重去消除这个偏移。

[手柄与专项](../../../reference/rl-v76/pure/road-r/flat-scores.tsv.gz)中，两档飞智实录平地和驾驶场均跑满 127.92 秒。1 ms 下相对整形参考的速度 MAE 为 0.03687、0.07311 m/s，相对原始请求为 0.18200、0.21359 m/s。运动档两档均为 3/4，90 秒记录在末秒停车失分。满转和相邻转向 [960/960](../../../reference/rl-v76/pure/road-r/1b-turns.tsv.gz)。

[坡停专项](../../../reference/rl-v76/pure/road-r/1b-slopes.tsv.gz)全部跑满 40 秒。第 16 秒双轮还在坡段的有 120/160，之后 24 秒一直在坡段的只有 76/160。6°、12° 上坡分别为 28/40、0/40，下坡分别为 32/40、16/40。6° 上坡持续留在坡段的 28 场仍平均移动 1.39 m。增加坡停练习未解决坡上停车。

## 改动到底起了什么作用

- **再起步覆盖改善。** [312 局启停训练](../../../reference/rl-v76/pure/road-r/parking.tsv.gz)有 624 次再起步，原 1b 没有一次在重新出发前锁存，1b-R 有 584 次。固定末批网络和随机样本，[另六条指令](../../../reference/rl-v76/pure/road-r/restart.tsv)的 12 次再起步，恒定探索锁存 1 次，逐拍收缩和关探索均为 11 次。能锁存不代表能回到原点。
- **高速练习增加。** [满难度平地脚本](../../../reference/rl-v76/pure/road-r/scripts.tsv.gz)中，正向速度 ≥2.95 m/s 的转弯从 12 路、8 种构型增加到 50 路、10 种构型。400 次出发均达到过 2.5 m/s。[十车起步](../../../reference/rl-v76/pure/road-r/fast.tsv)仍有代价，1 ms 下 2～4.5 秒的速度 MAE 从 1a 的 0.16672、原 1b 的 0.19127 升至 0.22596 m/s。正式速度窗仍为 4.5～5.8 秒。
- **低附着反复复位减少。** [满难度 μ=0.10](../../../reference/rl-v76/pure/road-r/friction.tsv) 物理终止从 3,367 降到 219 次，前两秒终止从 2,156 降到 46 次。该档采样时间也从 288,000 拍降到 40,667 拍。234 次出发只有 7 次跑满，另 8 次换场截断。不能用终止次数下降证明已经学会冰面行驶。
- **解冻初期的改善没持续。** [正式预热](../../../reference/rl-v76/pure/road-r/warmup.tsv)最后十批，驾驶场有一次物理终止，更新前价值预测对 GAE 引导目标的误差 RMS 为 11.18。原 1b 同期为 2.61。第 51～150 批收缩探索组的最大提案 KL 从 0.10087 降至 0.03097，但全程 3,200 个可更新批里仍有 3,160 批发生减半，接受的更新从 10,067 次降到 7,988 次。驻车组提案越界的批次从 3,004 降到 2,412，驾驶组从 55 升至 613。这些分组有重叠。第 1,776 和 3,140 批各有一个提案被拒，均恢复参数与 Adam 状态。实际接受的[分组 KL](../../../reference/rl-v76/pure/road-r/windows.tsv)均在 0.005 内。

## 计算成本和中断复核

[配置](../../../reference/rl-v76/pure/road-r/config.json)使用流 0，种子 1661000000，24 个 CPU 线程采样，RTX 5080 做 PPO 更新。48 路 × 128 拍 × 3,250 批共 19,968,000 拍，含 50 批 Critic 预热。完整执行耗时 1,018.57 秒，其中采样 847.97 秒、更新 65.87 秒，其余含场地构建和监控。21,912 次出发中，18,539 次到时，2,403 次物理终止，970 次换场截断。没有使用公开 352 场或独立盲测。

首次执行在第 3,134 批更新前触发概率比检查，另耗时约 995 秒。该批一拍共模输出在原生和 GPU 单精度间相差 1.91e-6，实际标准差 0.01248，起始概率比偏差 0.000287。修订后有限超差会整批改用双精度前向、损失与 KL，依旧按采样时记录的行为分布计算，超过 0.0002 仍停。没有忽略样本。

从原始起点重放，前 3,133 批的 40 个非计时字段逐项一致，8 个过程检查点的原始权重、EMA 和监控逐场表均字节一致。只有第 3,134 批用了双精度，该批偏差 0.000044，[全部批次](../../../reference/rl-v76/pure/road-r/updates.tsv.gz)最终最大偏差 0.000140 以内。中断运行未作为第二颗种子或额外训练步数。归档中沿用脚本的 `1b-*` 文件名，`road-r/` 下对应本次 1b-R。
## 复现

在 TrayBot-C 目录激活 traybot 环境，使用编译好的 build-rl。只看末批成绩时，用下面这组命令。第一条道路复测保留两个步长和两种摆盘，第二条同时复测原始权重和 EMA。

~~~bash
set -e
export PYTHONPATH=build-rl:rl:tools OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export CUBLAS_WORKSPACE_CONFIG=:4096:8
a=reference/rl-v76/pure
d=$(mktemp -d run/v76pure-r-XXXXXXXX)
(cd "$a/road-r" && sha256sum -c --quiet SHA256SUMS)
python rl/v76pure_road.py "$a/road-r/ema.npy" "$d/roads" > "$d/roads.log" 2>&1
python rl/v76pure_eval.py "$a/road-r" "$d/final" --full > "$d/final.log" 2>&1
cmp "$d/roads/summary.tsv" "$a/road-r/1b-roads.tsv"
cmp "$d/final/summary.tsv" "$a/road-r/flat.tsv"
~~~

从 1a 重训时保留上述环境变量和 `a`，另建目录。1a 逐场表取自已校验的归档。原 1b 重新运行，核对全部 296 行。下列命令串行列出，实验时前八次道路检查与后续训练并行。

~~~bash
d=$(mktemp -d run/v76pure-r-XXXXXXXX)
for dir in flat road; do (cd "$a/$dir" && sha256sum -c --quiet SHA256SUMS); done
mkdir "$d/flat-check" "$d/base" "$d/base-extra"
cp "$a/flat/summary.tsv" "$d/flat-check/"
gzip -dc "$a/flat/scores.tsv.gz" > "$d/flat-check/scores.tsv"
cp "$a/road/1a-roads.tsv" "$d/base/summary.tsv"
gzip -dc "$a/road/1a-scores.tsv.gz" > "$d/base/roads.tsv"
for x in turns slopes; do
    gzip -dc "$a/road/1a-$x.tsv.gz" > "$d/base-extra/$x.tsv"
done
python rl/v76pure_road.py "$a/road/ema.npy" "$d/old" > "$d/old.log" 2>&1
gzip -dc "$a/road/1b-scores.tsv.gz" | cmp - "$d/old/roads.tsv"
python -u rl/v76pure_train.py "$d/road" --road-from "$a/flat/ema.npy" --revised > "$d/train.log" 2>&1
for n in 0100 0250 0500 1000 1500 2000 2500 3000; do
    p="$d/road/batch-$n"
    python rl/v76pure_road.py "$p/ema.npy" "$p/development" --mode monitor --workers 6 >> "$d/development.log" 2>&1
done
p="$d/road/batch-3250"
python rl/v76pure_road.py "$p/ema.npy" "$d/roads" > "$d/roads.log" 2>&1
python rl/v76pure_eval.py "$p" "$d/final" --full > "$d/final.log" 2>&1
python rl/v76pure_road.py "$p/raw.npy" "$d/raw-roads" > "$d/raw.log" 2>&1
python rl/v76pure_road.py "$p/ema.npy" "$d/extra" --mode extras > "$d/extra.log" 2>&1
python rl/v76pure_road_report.py "$d" "$d/results" > "$d/report.log" 2>&1
(cd "$d/results" && sha256sum -c --quiet SHA256SUMS)
~~~
