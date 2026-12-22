#!/usr/bin/env bash
# D250，200 Hz，第二轮 DAgger。所有产物写到新目录。
set -euo pipefail
cd "$(dirname "$0")/.."
unset LD_LIBRARY_PATH
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/build-rl:$PWD/rl:$PWD/tools"
prefix=e25e
control=reference/rl-e25c/taper
evaluation=--second
train=()
train_only=false
for option in "$@"; do
    case "$option" in
        --recovery) prefix=e25g ;;
        --vibration)
            prefix=e25f
            control=reference/rl-e25e/heading
            evaluation=--vibration
            train=(--vibration)
            ;;
        --train-only) train_only=true ;;
        *) echo "用法 bash tools/dagger-second.sh [--train-only] [--vibration | --recovery]" >&2; exit 2 ;;
    esac
done
mkdir -p run
z=$(mktemp -d "run/$prefix-XXXXXXXX")
echo "实验目录 $z"
mkdir "$z/demos"
python - "$z/demos" > "$z/demos.log" 2>&1 <<'PY'
from pathlib import Path
import sys
from bc_data import collect, plan
for split, blocks in (("train", 8), ("valid", 1)):
    collect(plan(split, blocks), Path(sys.argv[1])/(split+"-200"), 24, 200)
PY
grep -E '(train|valid)-200/' reference/rl-e2/samples.sha256 > "$z/teacher.sha256"
(cd "$z/demos" && sha256sum -c ../teacher.sha256) > "$z/demos-check.log" 2>&1
python rl/dagger.py --out "$z/correct" > "$z/correct.log" 2>&1
for s in stand2 dagger2; do
    python rl/dagger.py --split "$s" --out "$z/$s" > "$z/$s.log" 2>&1
done
if [[ $prefix == e25g ]]; then
    python rl/recovery_gap.py --weights reference/rl-e25f --out "$z/gap" > "$z/gap.log" 2>&1
    python rl/recovery_train.py --run "$z" --out "$z/third" > "$z/third.log" 2>&1
    if [[ $train_only == true ]]; then exit 0; fi
    for step in normal half; do
        flags=()
        if [[ $step == half ]]; then flags=(--half); fi
        python rl/bc_eval.py "${flags[@]}" --trace --out "$z/$step" "$z"/third/*/bc-0060.npz > "$z/$step.log" 2>&1
    done
    python rl/recovery_eval.py --run "$z" --out "$z/g-eval" > "$z/g-eval.log" 2>&1
    cat "$z/g-eval.log"
    exit 0
fi
python rl/dagger_second.py "${train[@]}" --run "$z" --out "$z/models" > "$z/train.log" 2>&1
if [[ $train_only == true ]]; then
    exit 0
fi
for step in normal half; do
    flags=()
    if [[ $step == half ]]; then flags=(--half); fi
    python rl/bc_eval.py "${flags[@]}" --out "$z/base-$step" "$control"-*.npz > "$z/base-$step.log" 2>&1
    python rl/bc_eval.py "${flags[@]}" --trace --out "$z/new-$step" "$z"/models/*/bc-0060.npz > "$z/new-$step.log" 2>&1
done
python rl/bc_eval.py --out "$z/intermediate" "$z"/models/*/bc-00{15,30,45}.npz > "$z/intermediate.log" 2>&1
python rl/eval_dagger.py "$evaluation" --run "$z" --out "$z/evaluation" > "$z/eval.log" 2>&1
cat "$z/eval.log"
if [[ $evaluation == --second ]]; then
    python rl/check_second.py --run "$z" --out "$z/controls" > "$z/controls.log" 2>&1
    cat "$z/controls.log"
fi
