#!/usr/bin/env bash
# 从同一份 Phase A 站立权重独立训练驾驶分支。
set -euo pipefail
z=$1
shift
offset=${1:-0}
cd "$(dirname "$0")/.."
export PYTHONPATH=build-rl:rl:tools
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1 CUBLAS_WORKSPACE_CONFIG=:4096:8
python rl/v7_episode.py "$z/ep2" "$z/reg/start.npy" $((180000000+offset)) 400
python rl/v7_episode.py "$z/ep3" "$z/ep2/actor-400.npy" $((181000000+offset)) 360
python rl/v7_train.py "$z/tune" "$z/ep3/actor-360.npy" $((183000000+offset)) 1000
python rl/v7_episode.py "$z/changes" "$z/tune/actor-1000.npy" $((184000000+offset)) 300
python rl/v7_episode.py "$z/refine" "$z/changes/actor-300.npy" $((185000000+offset)) 300
python rl/v7_dev.py "$z/r1" "$z/refine/actor-300.npy"
