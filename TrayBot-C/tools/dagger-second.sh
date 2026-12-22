#!/usr/bin/env bash
# D250，200 Hz，第二轮 DAgger。所有产物写到新目录。
set -euo pipefail
cd "$(dirname "$0")/.."
unset LD_LIBRARY_PATH
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/build-rl:$PWD/rl:$PWD/tools"
if (( $# > 1 )) || [[ -n ${1:-} && $1 != --train-only ]]; then
    echo "用法 bash tools/dagger-second.sh [--train-only]" >&2
    exit 2
fi
mkdir -p run
z=$(mktemp -d run/e25e-XXXXXXXX)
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
python rl/dagger_second.py --run "$z" --out "$z/models" > "$z/train.log" 2>&1
if [[ ${1:-} == --train-only ]]; then
    exit 0
fi
for step in normal half; do
    flags=()
    if [[ $step == half ]]; then flags=(--half); fi
    python rl/bc_eval.py "${flags[@]}" --out "$z/base-$step" reference/rl-e25c/taper-*.npz > "$z/base-$step.log" 2>&1
    python rl/bc_eval.py "${flags[@]}" --trace --out "$z/new-$step" "$z"/models/*/bc-0060.npz > "$z/new-$step.log" 2>&1
done
python rl/bc_eval.py --out "$z/intermediate" "$z"/models/*/bc-00{15,30,45}.npz > "$z/intermediate.log" 2>&1
python rl/eval_dagger.py --second --run "$z" --out "$z/evaluation" > "$z/eval.log" 2>&1
cat "$z/eval.log"
python rl/check_second.py --run "$z" --out "$z/controls" > "$z/controls.log" 2>&1
cat "$z/controls.log"
