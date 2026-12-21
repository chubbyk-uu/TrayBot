#!/usr/bin/env bash
# 单次运行只创建新目录。BIN 可指向保留的 Release 可执行程序。
set -euo pipefail
cd "$(dirname "$0")/.."
bin=${BIN:-./build/traybot}
out=${1:-run/accept-$(date +%Y%m%d-%H%M%S)}
if [[ $(realpath -m "$out") != "$PWD/run/"* || -e $out ]]; then
  echo "Use a new directory under run/" >&2
  exit 2
fi
mkdir -p "$out/logs"
hardware=${HARDWARE:-d250}
controller=${CONTROLLER:-classical}
function run_case() {
    local name=$1 expected=$2
    shift 2
    local command=("$bin" "$@")
    if [[ $1 != replay ]]; then
        command+=(--hardware "$hardware" --controller "$controller")
    fi
    command+=(--headless --out "$out/$name")
    printf '%q ' "${command[@]}" >> "$out/logs/commands.sh"
    printf '\n' >> "$out/logs/commands.sh"
    local result=0
    "${command[@]}" > "$out/logs/$name.log" 2>&1 || result=$?
    printf '%s %d %d\n' "$name" "$result" "$expected" >> "$out/logs/exit-codes.txt"
    if [[ $result != "$expected" ]];then
        echo "Unexpected status $result from $name" >&2
        status=1
    fi
}
status=0
run_case M0 0 check
run_case h780 0 check --height-mm 780 --mode linear_density
run_case h781 0 check --height-mm 781.25 --mode fixed_mass
run_case M1 0 test --stage M1 --height-mm 830
run_case M2 0 test --stage M2
run_case M3 0 test --stage M3 --tray-mode closed_loop --seed 0
run_case compare 0 test --stage M3 --compare
run_case M4 0 test --stage M4 --seed-range 0:19
run_case stress 0 test --stage M3 --stress
for stage in M1 M2 M4; do
    run_case "$stage-half" 0 test --stage "$stage" --dt-ms 0.5
done
run_case stress-half 0 test --stage M3 --dt-ms 0.5 --stress
run_case edge 0 test --stage M3 --edge-error .1
run_case jitter 0 test --stage M3 --jitter-ms 5
run_case drop 0 test --stage M3 --drop .1
run_case blind 1 test --stage M3 --drop 1
run_case sweep 0 sweep --all-heights --both-modes
for src in M1/tilt5 M2/ball40_40 M3/nominal M4/seed17 compare/nominal/level compare/nominal/half jitter/nominal; do
    run_case "verify-${src//\//-}" 0 replay --run "$out/$src" --verify
done
run_case bench 0 bench --speed unlimited
echo "Finished $(wc -l < "$out/logs/exit-codes.txt") commands. Status $status."
exit "$status"
