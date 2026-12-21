#!/usr/bin/env bash
set -euo pipefail
command -v xdotool >/dev/null || { echo "xdotool is required" >&2; exit 2; }
root=$1
mkdir -p run
[[ $(realpath -m "run/$root") == "$PWD/run/"* && ! -e "run/$root" && ! -e "run/$root-window.log" ]] || exit 2
"${GUI:-./build-ui/traybot}" demo --dt-ms 0.5 --speed 1 --out "run/$root" >"run/$root-window.log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true' EXIT
function target_window(){
  window=
  for attempt in {1..150}; do
    window=$(xdotool search --all --onlyvisible --pid "$pid" --name 'TrayBot' 2>/dev/null | head -1 || true)
    if [[ -n $window ]];then break;fi
    sleep .1
  done
  [[ -n $window ]]
  test "$(xdotool getwindowpid "$window")" = "$pid"
}
function press(){
  xdotool key --window "$window" "$1"
}
target_window
sleep 1.1
press space
sleep .2
press period
sleep .2
press space
sleep .3
press r
sleep 1.5
target_window
press bracketleft
sleep 1.5
target_window
press equal
sleep .4
press F12
wait "$pid"
