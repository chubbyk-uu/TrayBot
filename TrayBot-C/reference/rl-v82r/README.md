# V8-2R 数据与复测

[报告与结论](../../docs/V8-2R.md) · [原 SAC、同课程 PPO](../rl-v8/) · [依赖](../../docs/Training.md)

D250，固定球底盘。下表的 `old` 指原 SAC，`new` 指修正版。原版目录没有改动。修正版档案中的 `sac-9750` 与原版同名，核对时务必带上父目录。

| 文件夹 | 内容 |
|---|---|
| `preflight` | 192 组旧经验梯度比较、第 1,850 批旧网络动作探针、51 批独立预检 |
| `short`、`sac` | 第 1,850、9,750 批的原始与 EMA 均值权重、训练曲线、课程、首次失败、抽检和最差驻车轨迹 |
| `short-report`、`sac-report` | 同步数新旧 SAC 的坡道、动作方向、道路得失与两组熵偏差 |
| `critics` | 两个时点的训练期 Q、目标 Q、原始策略和温度。只供离线核对。两个压缩表是末批冻结策略的 16 步回算 |
| `parking` | 12° 上坡停车双步长 40 条记录及从松杆前一秒开始的逐拍轨迹 |
| `budgets`、`eval` | 末批和等时快照及双步长逐场成绩。PPO 来自原归档，未重训 |
| `pairs`、`verify` | 修正版与 PPO 的配对表、两次独立复测的校验值 |

## 复测已冻结的模型

在 `TrayBot-C` 目录使用训练环境和 `build-rl`。只读开发与训练数据，所有输出都进新目录。下面的命令不启动训练。

```bash
export PYTHONPATH="$PWD/build-rl:$PWD/rl:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
r=reference/rl-v82r
o=reference/rl-v8
v=$(mktemp -d run/v82r-check-XXXXXXXX)
(cd "$r" && sha256sum --quiet -c SHA256SUMS)
for m in sac-9750 sac-6650; do
  python rl/v8_eval.py eval "$r/budgets/$m.npy" "$v/$m" >"$v/$m.log" 2>&1 || exit 1
  python rl/v8_eval.py compare "$r/eval/$m" "$v/$m"
done
cp -r "$o/eval/ppo-9750" "$v/"
python rl/v8_compare.py "$r/budgets" "$v" "$v/pairs" >"$v/pairs.log" 2>&1
diff -rq "$r/pairs" "$v/pairs"
python rl/v8r_parking.py "$r/sac/ema.npy" "$v/sac-9750" "$v/parking" >"$v/parking.log" 2>&1
diff -rq "$r/parking" "$v/parking"
```

动作方向复核使用同一拍正负一个标准差，按末批或短训时点各自的噪声尺度。相同的坡度和时间并不保证两个策略到达完全相同的物理状态。每对扰动只改首拍，后续随机序列相同。原始策略使用含熵的回报，EMA 不加探索。完整的诊断输入不依赖本机训练断点。

```bash
for s in short sac; do
  mkdir "$v/$s"
  python rl/v8_direction.py "$o/$s" "$v/$s/old.tsv" --snapshot "$r/critics/$s-old.pt" >"$v/$s/old.log" 2>&1
  python rl/v8_direction.py "$r/$s" "$v/$s/new.tsv" --snapshot "$r/critics/$s-new.pt" >"$v/$s/new.log" 2>&1
  python rl/v8r_review.py "$o/$s" "$r/$s" "$v/$s" "$v/$s-report" >"$v/$s-review.log" 2>&1
  diff -rq "$r/$s-report" "$v/$s-report"
done
python rl/v8r_windows.py "$o/sac" "$v/old.tsv.gz" --snapshot "$r/critics/sac-old.pt"
python rl/v8r_windows.py "$r/sac" "$v/new.tsv.gz" --snapshot "$r/critics/sac-new.pt"
```

## 复现训练

只在需要重建整轮时执行。V8-2R 的两次启动合计一颗种子，不接受其他版本权重。每段完成后先看[复核标准](../../docs/V8-2R.md)，触发暂停条件就保留现场，不执行后续命令。

```bash
v=$(mktemp -d run/v82r-train-XXXXXXXX)
python -m unittest -v test_v8 test_v8_eval test_v8r >"$v/tests.log" 2>&1
python rl/v8_train.py "$v/smoke" sac --revised --smoke >"$v/smoke.log" 2>&1
python rl/v8_train.py "$v/sac" sac --revised >"$v/short.log" 2>&1
python rl/test_v8_restore.py "$v/sac" >"$v/restore.log" 2>&1
python rl/v8_archive.py "$v/sac" "$v/short" >"$v/short-export.log" 2>&1
```

短训通过后才从原断点继续。保留两段各自的 `optimizer.pt` 才能重建两个时点的 Q 探针。

```bash
cp "$v/sac/optimizer.pt" "$v/optimizer-1850.pt"
python rl/v8_train.py "$v/sac" sac --revised --continue-sac >"$v/long.log" 2>&1
python rl/v8_archive.py "$v/sac" "$v/full" >"$v/full-export.log" 2>&1
python rl/v8_archive.py "$v/sac" "$v/check" --reproduce >"$v/reproduce.log" 2>&1
```

本轮工作目录为 `run/v82r-gGs3ZU2x`。旧经验梯度分析需要原 SAC 的 200 万条回放，训练目录含约 3 GB 的 `resume.pt`，Git 只保存分析结果。原机命令为 `python rl/v8_loss_audit.py run/v81-bpJgcpb2/sac/resume.pt "$v/loss.tsv"`。重训可能受硬件和库版本影响，跨机器优先用冻结权重验证。
