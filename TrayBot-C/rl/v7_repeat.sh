#!/usr/bin/env bash
# 三条训练链共用已通过验收的 Phase A 起点，B/C 独立采样。
set -euo pipefail
cd "$(dirname "$0")/.."
z=$1
offset=$2
export PYTHONPATH=build-rl:rl:tools
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1 CUBLAS_WORKSPACE_CONFIG=:4096:8
mkdir "$z"
python rl/v7_migrate.py "$z/reg"
bash rl/v7_course.sh "$z" "$offset"
python rl/v7_train.py "$z/hills" "$z/refine/actor-300.npy" $((200000000+offset)) 1200 terrain
python rl/v7_dev.py "$z/h1" "$z/hills/actor-1200.npy"
python rl/v7_episode.py "$z/skip" "$z/hills/actor-1200.npy" $((203000000+offset)) 360 transitions
python rl/v7_dev.py "$z/s1" "$z/skip/actor-360.npy"
