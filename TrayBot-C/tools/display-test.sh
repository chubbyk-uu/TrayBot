#!/usr/bin/env bash
# 在线与只读回放使用同一份轨迹、同一 GPU 与同一显示速率。
# 参数依次为新目录、可选的原始长测目录及其可选的整卡显存记录。
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:?Specify a new directory under run/}
live=${2:-"$out/live"}
first=${3:-"$out/live-device.csv"}
gui=${GUI:-./build-ui/traybot}
sdk=${MUJOCO_ROOT:-"$PWD/.deps/mujoco-4.2.0"}
if [[ $(realpath -m "$out") != "$PWD/run/"* || -e "$out" ]]; then
    echo "Use a new directory under run/" >&2
    exit 2
fi
py=${PYTHON:-python3}
"$py" tools/display_memory.py --help >/dev/null
eigen=${EIGEN3_INCLUDE_DIR:-$(pkg-config --cflags-only-I eigen3 | awk '{print substr($1,3)}')}
test -e "$eigen/Eigen/Core" || { echo "Set EIGEN3_INCLUDE_DIR" >&2; exit 2; }
mkdir -p "$out"
c++ -std=c++20 -O3 -DNDEBUG -DEIGEN_MPL2_ONLY -DmjUSEPLATFORMSIMD -Iinclude -Ireference \
    -isystem "$eigen" -isystem "$sdk/include" tests/sample_size.cpp -o "$out/sample-size"
"$out/sample-size" >"$out/sizes.json"
probe=""
function end_measurement() {
    if [[ -n "$probe" ]]; then
        kill -TERM "$probe" 2>/dev/null || true
        wait "$probe" || true
        probe=""
    fi
}
trap end_measurement EXIT
function measure_display() {
    local samples=$1
    shift
    if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then
        nvidia-smi --query-gpu=timestamp,index,name,memory.used,utilization.gpu --format=csv,nounits -l 2 >"$samples" &
        probe=$!
    fi
    "$gui" "$@"
    end_measurement
}
if (( $# < 2 )); then
    measure_display "$first" drive --input keyboard --duration-s 300 --controller "${CONTROLLER:-mpc21}" --hardware "${HARDWARE:-d250}" \
        --terrain route --grade-deg 8 --out "$live" >"$out/live.log" 2>&1
fi
measure_display "$out/replay-device.csv" replay --run "$live" --speed 1 --out "$out/replay" >"$out/replay.log" 2>&1
args=(--live "$live" --playback "$out/replay" --out "$out/memory" --sizes "$out/sizes.json")
if [[ -s "$first" && -s "$out/replay-device.csv" ]]; then
    args+=(--gpu "$first" "$out/replay-device.csv")
    if [[ -n ${GPU_INDEX:-} ]]; then args+=(--gpu-index "$GPU_INDEX"); fi
fi
"$py" tools/display_memory.py "${args[@]}"

