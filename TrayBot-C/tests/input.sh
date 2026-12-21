#!/usr/bin/env bash
# Target only the test process's GLFW window. Never send a key to the active desktop.
set -euo pipefail
command -v xdotool >/dev/null || { echo "xdotool is required" >&2; exit 2; }
root=$1
mkdir -p run
[[ $(realpath -m "run/$root") == "$PWD/run/"* && ! -e "run/$root" && ! -e "run/$root-window.log" ]] || exit 2
"${GUI:-./build-ui/traybot}" drive --input keyboard --duration-s 15 --out "run/$root" >"run/$root-window.log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true' EXIT
window=
for attempt in {1..100}; do
    window=$(xdotool search --all --onlyvisible --pid "$pid" --name 'TrayBot' 2>/dev/null | head -1 || true)
    if [[ -n $window ]];then break;fi
    sleep .1
done
[[ -n $window ]]
test "$(xdotool getwindowpid "$window")" = "$pid"
function send_to_traybot(){
  xdotool "$1" --window "$window" "$2"
}
sleep 1
send_to_traybot key space
sleep .3
send_to_traybot key period
sleep .2
# Two views at the same simulation time must produce two different images.
send_to_traybot key F12
sleep .5
shots=("run/$root"/view-*.png)
test "${#shots[@]}" = 1
test -s "${shots[0]}"
stem=${shots[0]%.png}
send_to_traybot key 4
send_to_traybot key F12
sleep .5
test -s "$stem-1.png"
if cmp -s "$stem.png" "$stem-1.png"; then exit 1; fi
# Force libpng to fail without making the experiment logs unwritable.
mkdir "$stem-2.png"
send_to_traybot key F12
for attempt in {1..50}; do
    if grep -Fq "F12: PNG write failed for $stem-2.png: " "run/$root-window.log"; then break; fi
    sleep .1
done
grep -Fq "F12: PNG write failed for $stem-2.png: " "run/$root-window.log"
rmdir "$stem-2.png"
send_to_traybot key 1
send_to_traybot key space
sleep .3
send_to_traybot keydown w
sleep 2.8
send_to_traybot keydown a
sleep 2.1
send_to_traybot keyup a
sleep .4
send_to_traybot keyup w
sleep 2
send_to_traybot key 4
send_to_traybot key b
sleep .3
send_to_traybot key F12
sleep .5
send_to_traybot key b
send_to_traybot key 5
send_to_traybot key x
sleep .3
send_to_traybot key F12
sleep .5
send_to_traybot key 1
send_to_traybot keydown s
sleep 1.3
send_to_traybot keyup s
wait "$pid"
shots=("run/$root"/view-*.png)
test "${#shots[@]}" = 4
