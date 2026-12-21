#!/usr/bin/env bash
# 串行测量不同控制器的平地和坡道颠簸。避免同时启动视频导出和不限速批测。
set -euo pipefail
cd "$(dirname "$0")/.."
gui=${GUI:-./build-ui/traybot}
out=${1:-run/bench-$(date +%Y%m%d-%H%M%S)}
if [[ $# -gt 2 || ( $# -eq 2 && $2 != --impact ) ]]; then
    echo "Usage: bash tools/benchmarks.sh [run/output [--impact]]" >&2
    exit 2
fi
if [[ $(realpath -m "$out") != "$PWD/run/"* || -e "$out" ]]; then
    echo "Use a new benchmark directory under run/" >&2
    exit 2
fi
mkdir -p "$out/logs"
status=0
function benchmark_controller() {
    local name=$1 algorithm=$2 rc=0
    shift 2
    local command=("$gui" bench --hardware "${HARDWARE:-d250}" --controller "$algorithm" "$@" --out "$out/$name")
    printf '%q ' "${command[@]}" >>"$out/logs/commands.sh"
    printf '\n' >>"$out/logs/commands.sh"
    "${command[@]}" >"$out/logs/$name.log" 2>&1 || rc=$?
    printf '%s %d\n' "$name" "$rc" >>"$out/logs/exit-codes.txt"
    if ((rc)); then status=1; fi
}
benchmark_controller flat-v1 classical
benchmark_controller flat-v2 mpc
benchmark_controller flat-v21 mpc21
benchmark_controller route-v1 classical --terrain route --grade-deg 8
benchmark_controller route-v2 mpc --terrain route --grade-deg 8
benchmark_controller route-v21 mpc21 --terrain route --grade-deg 8
if [[ ${2:-} == --impact ]]; then
    impact=(--terrain pit --side left --relief-mm 40 --target-mps 3 --stabilization recovery)
    benchmark_controller pit-v1 classical "${impact[@]}"
    benchmark_controller pit-v21 mpc21 "${impact[@]}"
    benchmark_controller pit-v2 mpc "${impact[@]}"
fi
cat "$out/logs/exit-codes.txt"
exit "$status"

