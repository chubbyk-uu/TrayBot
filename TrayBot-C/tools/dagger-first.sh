#!/usr/bin/env bash
# E2.5-C 从冻结的 E2 权重重做采集、训练和独立闭环评估。
set -euo pipefail
cd "$(dirname "$0")/.."
unset LD_LIBRARY_PATH
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/build-rl:$PWD/rl:$PWD/tools"
mkdir -p run
z=$(mktemp -d run/e25c-XXXXXXXX)
echo "实验目录 $z"

python rl/shadow.py --out "$z/alignment" > "$z/alignment.log" 2>&1
for file in checks.json teacher.tsv student.tsv; do
    cmp "reference/rl-e25/$file" "$z/alignment/$file"
done

python - "$z/demos" > "$z/demos.log" 2>&1 <<'PY'
from pathlib import Path
import sys
from bc_data import collect, plan
from dagger import BLOCKS, VERSION, scenarios
out = Path(sys.argv[1])
out.mkdir()
for split, cases in (("train", plan("train", BLOCKS)), ("valid", plan("valid", 1)), (VERSION, scenarios())):
    collect(cases, out/(split+"-200"), 24, 200)
PY
grep -E '(train|valid)-200/' reference/rl-e2/samples.sha256 > "$z/teacher.sha256"
(cd "$z/demos" && sha256sum -c ../teacher.sha256) > "$z/demos-check.log" 2>&1
python rl/dagger.py --out "$z/correct" > "$z/correct.log" 2>&1
python rl/train_dagger.py --data "$z/demos" --source "$z/correct" --out "$z/models" > "$z/train.log" 2>&1
python rl/train_dagger.py --data "$z/demos" --expert --out "$z/expert" > "$z/expert-train.log" 2>&1

for step in normal half; do
    flags=()
    if [[ $step == half ]]; then flags=(--half); fi
    python rl/bc_eval.py "${flags[@]}" --out "$z/base-$step" reference/rl-e2/bc200.npz \
        reference/rl-e25/seed{2,3}.npz > "$z/base-$step.log" 2>&1
    python rl/bc_eval.py "${flags[@]}" --trace --out "$z/new-$step" \
        "$z"/models/*/bc-0060.npz > "$z/new-$step.log" 2>&1
    python rl/bc_eval.py "${flags[@]}" --trace --out "$z/expert-$step" \
        "$z"/expert/*/bc-0060.npz > "$z/expert-$step.log" 2>&1
done
python rl/bc_eval.py --out "$z/intermediate" "$z"/models/*/bc-00{15,30,45}.npz > "$z/intermediate.log" 2>&1
python rl/bc_eval.py --out "$z/expert-mid" "$z"/expert/*/bc-00{15,30,45}.npz > "$z/expert-mid.log" 2>&1
python rl/eval_dagger.py --run "$z" --out "$z/report" > "$z/report.log" 2>&1
cat "$z/report.log"
