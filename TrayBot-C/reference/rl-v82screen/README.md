# V8-2R 选模复核数据

[结论和筛选次序](../../docs/V8-Selection.md) · [原训练记录](../rl-v82r/README.md)

所有数据来自开发仿真。第 5,000 到第 9,750 批，每隔 50 批一份，共 96 份，种子 2014000000。两条原有基准记录仍在 `../rl-v82r/eval/sac-6650` 和 `../rl-v82r/eval/sac-9750`。

| 位置 | 读法 |
|---|---|
| `screen/models.npz`、`screen/summary.tsv.gz` | EMA 按批号升序存储，表中有原始 .npy 的 SHA-256、训练累计秒数和初筛指标。只含推理权重，不能用于恢复优化器或回放池。 |
| `screen/flat.tsv.gz`、`roads.tsv.gz`、`slope.tsv.gz` | 1 ms 固定球逐场数据。每份 87 场平地及长驻车、48 场开发道路、40 场坡停。 |
| `screen/windows.tsv.gz`、`candidates.tsv` | 全部达标的单点与三点窗口、按预定次序取出的复测名单。stable 为 False 的单点只能作诊断。 |
| `screen/early.tsv.gz` | 每到一个检查点，当时可见的最佳批号、保留名单、首次提示暂停的批号。空值表示没有满足相应条件的记录。 |
| `review/summary.tsv.gz`、`grades.tsv.gz`、`stops.tsv.gz` | 候选和两份原对照，1 ms 与 0.5 ms 分列。含自由球迁移、上下坡分段及 12° 坡停逐场。hybrid_drift_mm 是 830 mm 固定质量主车，free_max_mm 是全部 18 辆自由球车的最差净位移。 |
| `review/pairs.tsv.gz` | 与两个原始对照逐场比较。gained 和 lost 列出得失，带 finish 的列单独看完赛。误差均值只算两组共同通过的道路。 |
| `review/sac-*/`、`review/repeat.sha256` | 新增候选完整复测表，以及首选独立复测后核对过的校验值。 |

## 用现有权重复测

在 `TrayBot-C` 下使用[训练环境](../../docs/Training.md)和 `build-rl`。只做推理，不启动训练。每次使用新目录。原始第 6,650 和 9,750 批复用已有两次全量复测的成绩，筛选程序会再核对其子集。

```bash
set -e
export PYTHONPATH="$PWD/build-rl:$PWD/rl:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
r=reference/rl-v82screen
(cd "$r" && sha256sum --quiet -c SHA256SUMS)
(cd reference/rl-v82r && sha256sum --quiet -c SHA256SUMS)
mkdir -p run
d=$(mktemp -d run/v82-screen-XXXXXXXX)
python "$r/audit.py"
python rl/v8_select.py restore "$r/screen" "$d/models"
python rl/v8_rescreen.py "$d/models" "$d/scan" >"$d/scan.log" 2>&1
python rl/v8_select.py pack "$d/models" "$d/scan" "$d/screen" >"$d/pack.log" 2>&1
cmp "$d/screen/candidates.tsv" "$r/screen/candidates.tsv"
mkdir "$d/review"
for batch in 6700 8050 5950; do
    python rl/v8_eval.py eval "$d/models/0$batch/ema.npy" "$d/review/sac-$batch" >"$d/$batch.log" 2>&1
done
python rl/v8_eval.py eval "$d/models/06700/ema.npy" "$d/review/repeat" >"$d/repeat.log" 2>&1
python rl/v8_candidates.py "$d/models" "$d/scan" "$d/screen/candidates.tsv" "$d/review" >"$d/review.log" 2>&1
for name in summary grades stops pairs; do
    cmp "$d/review/$name.tsv.gz" "$r/review/$name.tsv.gz"
done
```

跨机器或依赖版本变更时，压缩字节和浮点末位可能变化。先核对还原的每份权重哈希，再解压按工况检查数字。时间列沿用原训练记录，不包含本轮额外复测开销。

时间线用 `python "$r/curves.py" "$r/screen" "$d/curves.png"` 生成，需 Matplotlib 和中文字体。
