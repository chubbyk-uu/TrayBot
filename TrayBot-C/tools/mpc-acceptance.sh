#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
bin=${BIN:-./build/traybot}
mpc=${MPC:-mpc}
hardware=${HARDWARE:-d250}
if [[ $mpc != mpc && $mpc != mpc21 ]];then
   echo 'MPC must be mpc or mpc21' >&2
   exit 2
fi
out=${1:-run/mpc-$(date +%Y%m%d-%H%M%S)}
if [[ $(realpath -m "$out") != "$PWD/run/"* || -e $out ]];then
   echo "Use a new directory under run/" >&2
   exit 2
fi
mkdir -p "$out/logs"
status=0
function collect_case(){
  local name=$1
  shift
  local command=("$bin" "$@")
  if [[ $1 != replay ]]; then
    command+=(--hardware "$hardware")
  fi
  command+=(--headless --out "$out/$name")
  printf '%q ' "${command[@]}" >> "$out/logs/commands.sh"
  printf '\n' >> "$out/logs/commands.sh"
  local rc=0
  "${command[@]}" >"$out/logs/$name.log" 2>&1||rc=$?
  printf '%s %d\n' "$name" "$rc" >> "$out/logs/exit-codes.txt"
  if ((rc!=0));then echo "Unexpected status $rc from $name" >&2;status=1;fi
}
for maneuver in straight turn brake slalom;do
   for controller in classical "$mpc";do
       collect_case "$controller-$maneuver" test --controller "$controller" --stage M3 --maneuver "$maneuver"
   done
done
for task in M2 M4;do collect_case "$task" test --stage "$task" --controller "$mpc";done
for mode in compare stress;do
   collect_case "$mode" test --stage M3 --controller "$mpc" "--$mode"
done
collect_case M4-half test --stage M4 --controller "$mpc" --dt-ms .5
collect_case stress-half test --stage M3 --controller "$mpc" --dt-ms .5 --stress
collect_case jitter test --stage M3 --controller "$mpc" --jitter-ms 5
collect_case drop test --stage M3 --controller "$mpc" --drop .1
collect_case edge test --stage M3 --controller "$mpc" --edge-error .1
collect_case sweep sweep --controller "$mpc" --all-heights --both-modes
for trial in "$mpc-turn/nominal" "$mpc-slalom/nominal" "$mpc-brake/nominal" M4/seed15 stress/stress jitter/low; do
   collect_case "repeat-${trial//\//-}" replay --run "$out/$trial" --verify
done
collect_case bench bench --controller "$mpc" --speed unlimited
echo "Finished $(wc -l < "$out/logs/exit-codes.txt") commands. Status $status."
exit "$status"
