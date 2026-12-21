#!/usr/bin/env bash
# Exercise the command log at 1 kHz and reject invalid schedules before stepping.
set -euo pipefail
exe=$1
mkdir -p run
root=$(mktemp -d run/check-drive-XXXXXX)
trap 'rm -r -- "$root"' EXIT
function drive_input() {
    "$exe" drive --headless --inputs "$root" --controller mpc21 --duration-s 2 --out "$root/$1"
}
function drive_reject() {
    printf 't_us,wall_us,action,forward,yaw,rate\n%s\n' "$2" > "$root/inputs.csv"
    if drive_input "$1"; then
        echo "accepted invalid command log $1"
        exit 1
    fi
}
drive_reject future '2000000,0,0,1,0,0'
drive_reject order $'4000,0,0,1,0,0\n2000,0,0,0,0,0'
drive_reject fractional '5300,0,0,1,0,0'
drive_reject action '10000,0,4,0,0,0'
drive_reject speed '0,0,0,1.9,0,0'
drive_reject spin '0,0,0,0,2,0'
printf 't_us,wall_us,action,forward,yaw,rate\n0,0,0,0,0,0\n100000,0,0,1,0,0\n1000000,0,0,0,0,0\n' > "$root/inputs.csv"
drive_input scripted
"$exe" replay --verify --run "$root/scripted" --out "$root/verify"
cmp "$root/scripted/replay.bin" "$root/verify/rerun/replay.bin"
"$exe" drive --headless --inputs "$root" --controller mpc21 --duration-s 2 \
    --drive-profile sport --impact-guard --gimbal-tau-ms 5 --out "$root/lag"
"$exe" replay --verify --run "$root/lag" --out "$root/lag-verify"
cmp "$root/lag/replay.bin" "$root/lag-verify/rerun/replay.bin"
# A long uninterrupted command can take both the tray and the ball into free fall.
printf 't_us,wall_us,action,forward,yaw,rate\n0,0,0,1.2,0,0\n' > "$root/inputs.csv"
status=0
"$exe" drive --headless --terrain arena --inputs "$root" --controller mpc21 \
    --duration-s 30 --out "$root/outside" || status=$?
test "$status" = 1
grep -q '"end": "off_map"' "$root/outside/metrics.json"
