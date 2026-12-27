# V8-2R2 停车微调数据

[结果与判断](../../docs/V8-Stop.md) · [原策略与逐场表](../rl-v82screen/README.md)

两条分支都触发了停止条件。这里的权重专供复核。原始 SAC 种子都是 2014000000。`primary` 从第 8050 批开始，`backup` 从第 6700 批开始。子目录名是微调的追加批数。所有表中 `half=False` 为 1 ms，`True` 为 0.5 ms。

| 文件 | 用途 |
|---|---|
| `summary.tsv`、`pairs.tsv.gz` | 四份策略双步长复测。每份分别与自身起点配对，区分水平盘、随动盘和自由球。自由球使用 V7.6 组合托盘。`hybrid_drift_mm` 只指 830 mm 固定质量主车。 |
| `parents.tsv.gz`、`road-origin.tsv` | 两份原策略各 200 场上坡记录。主分支第 50 批水平盘与原策略过线情况发生变化的道路，核对起步前后的差别。 |
| 各分支的 `course.jsonl.gz`、`cost.json`、`updates.tsv.gz`、`reports.tsv` | 课程、各阶段成本、微调曲线与每 50 批检查。配对采样步数包含每条分支进入干预窗口前的步数。`stop.json` 中的 `best` 仅记录当时保留的单点候选，不能作为放行依据。 |
| `pool.tsv`、`preheat.tsv`、`probe.tsv`、`q-pairs.tsv.gz`、`q-direction.tsv`、`paired.tsv`、`after.tsv` | 建池、预热、共模动作方向检查，以及第二次预热前后的配对结果。`when` 是干预前的决策拍数，`stds` 是取正负的标准差倍数。 |
| 各批 `ema.npy`、`slope.tsv.gz`、`effect.tsv` | 策略权重、1 ms 坡停、同一观测去掉某项输入后的动作差。共模轮速目标增量单位 rad/s。带 25 后缀的列是交替幅值，方向随窗口首拍而定。 |
| `dev/`、`margin/`、`hill-stop.tsv.gz`、`alarms.tsv.gz` | 双步长开发结果、邻近坡度复测。有标准上坡告警时附上各场编号及告警场次从松杆前一秒开始的轨迹。备选第 100 批只做初筛。 |

在 TrayBot-C 目录下使用[训练环境](../../docs/Training.md)。只复核 8050 分支第 100 批的告警可执行

```bash
export PYTHONPATH="$PWD/build-rl:$PWD/rl:$PWD/tools"
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
cmake --build build-rl --target v76_native v76pure_native --parallel 6
r=reference/rl-v82r2
(cd "$r" && sha256sum --quiet -c SHA256SUMS)
d=$(mktemp -d run/v82r2-review-XXXXXXXX)
m="$r/primary/00100"
python rl/v8_stop_check.py "$m/ema.npy" "$d/margin" >"$d/margin.log" 2>&1
diff -qr "$m/margin" "$d/margin"
```

完整复测同一份策略时沿用上述变量，其他权重分别换目录。只使用开发集。

```bash
python rl/v8_eval.py eval "$m/ema.npy" "$d/dev" >"$d/dev.log" 2>&1
(cd "$d/dev" && sha256sum --quiet -c "$OLDPWD/$m/dev/SHA256SUMS")
python rl/v8r_parking.py "$m/ema.npy" "$d/dev" "$d/trace" >"$d/trace.log" 2>&1
```

完整优化器与回放池断点保留在试验机，Git 保存的是可供推理的均值 EMA。重现实验时在新的输出目录执行以下命令。主分支取 `n=8050`，备选取 `n=6700` 并使用另一个空目录。原试验先在主分支第 50 批暂停检查，再从完整断点运行到早停。

```bash
set -e
n=8050
d=$(mktemp -d run/v82r2-repeat-XXXXXXXX)
a="$d/training"
python rl/v8_stop_train.py "$a" --start "$n" >"$d/warm.log" 2>&1
python rl/v8_stop_probe.py "$a" >"$d/probe.log" 2>&1
python rl/v8_stop_pairs.py "$a/q_pairs.npz" --start "$n" >"$d/pairs.log" 2>&1
python rl/v8_stop_q.py "$a" >"$d/q.log" 2>&1
if [ "$n" = 8050 ]; then
    python rl/v8_stop_tune.py "$a" --limit 50 >"$d/first.log" 2>&1
fi
python rl/v8_stop_tune.py "$a" --limit 500 >"$d/tune.log" 2>&1
```
