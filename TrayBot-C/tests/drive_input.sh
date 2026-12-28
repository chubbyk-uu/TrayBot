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
# Same sport input on the cross-slope lane. Verify that replay selects the
# experimental controller and that it actually changes the closed loop.
printf 't_us,wall_us,action,forward,yaw,rate\n0,0,0,1.9,0,0\n' > "$root/inputs.csv"
for policy in mpc21 mpc22-448 mpc22-fast; do
    "$exe" drive --headless --inputs "$root" --controller "$policy" --duration-s 7 \
        --terrain arena --spawn cross --drive-profile sport --out "$root/$policy"
done
grep -q '"controller": "mpc22-448"' "$root/mpc22-448/manifest.json"
if cmp -s "$root/mpc21/replay.bin" "$root/mpc22-448/replay.bin"; then
    echo "V2.2 did not change the cross-slope run"
    exit 1
fi
"$exe" replay --verify --run "$root/mpc22-448" --out "$root/verify448"
cmp "$root/mpc22-448/replay.bin" "$root/verify448/rerun/replay.bin"
if cmp -s "$root/mpc22-448/replay.bin" "$root/mpc22-fast/replay.bin"; then
    echo "Fast profile did not change the drive"
    exit 1
fi
"$exe" replay --verify --run "$root/mpc22-fast" --out "$root/verify-fast"
cmp "$root/mpc22-fast/replay.bin" "$root/verify-fast/rerun/replay.bin"
"$exe" drive --headless --inputs "$root" --controller sac-drive --duration-s 7 \
    --terrain arena --spawn cross --drive-profile sport --out "$root/sac-drive"
grep -q '"controller": "sac-drive"' "$root/sac-drive/manifest.json"
grep -q '"actor_hz": 50' "$root/sac-drive/manifest.json"
grep -q '47183d68f471cf8578cf5122aeb153742e5ff04a8c6aaecd4fe7072e4c2b60fa' "$root/sac-drive/manifest.json"
grep -q 'b657adf4661c6e8b81ff3daf6fce701a086295f5b9e2fcee6c19a51107cabc48' "$root/sac-drive/manifest.json"
grep -q '"end": "time"' "$root/sac-drive/metrics.json"
"$exe" replay --verify --run "$root/sac-drive" --out "$root/verify-sac"
cmp "$root/sac-drive/replay.bin" "$root/verify-sac/rerun/replay.bin"
# A long uninterrupted command can take both the tray and the ball into free fall.
printf 't_us,wall_us,action,forward,yaw,rate\n0,0,0,1.2,0,0\n' > "$root/inputs.csv"
status=0
"$exe" drive --headless --terrain arena --inputs "$root" --controller mpc21 \
    --duration-s 30 --out "$root/outside" || status=$?
test "$status" = 1
grep -q '"end": "off_map"' "$root/outside/metrics.json"
# Frozen V4 student, manual step commands, stop, and deterministic reintegration.
cat > "$root/inputs.csv" <<'INPUT'
t_us,wall_us,action,forward,yaw,rate
0,0,0,0,0,0
2000000,0,0,1.2,0,0
6000000,0,0,1.2,0.6,0
9000000,0,0,1.2,0,0
11000000,0,0,0,0,0
INPUT
"$exe" drive --headless --inputs "$root" --controller dagger --duration-s 16 --out "$root/dagger"
grep -q '"controller": "dagger"' "$root/dagger/manifest.json"
grep -q '"ball_estimator": "imu_compensated"' "$root/dagger/manifest.json"
grep -q '"actor_hz": 200' "$root/dagger/manifest.json"
grep -q '"end": "time"' "$root/dagger/metrics.json"
awk -F, 'NR>1 {
    if ($1 % 5000) {for (i=51;i<=54;i++) if ($i!=last[i]) exit 1}
    for (i=51;i<=54;i++) last[i]=$i
    if ($5>1 && $6>0.4) moving=1
} END {if (!moving) exit 1}' "$root/dagger/telemetry.csv"
"$exe" replay --verify --run "$root/dagger" --out "$root/dagger-verify"
cmp "$root/dagger/replay.bin" "$root/dagger-verify/rerun/replay.bin"
# Regression from the original stick recording. A mismatched ball estimator
# produces a large oscillation even though the simulator reaches the time limit.
"$exe" drive --headless --controller dagger --terrain arena --inputs reference/drive-dagger \
    --duration-s 60 --out "$root/stick"
grep -q '"end": "time"' "$root/stick/metrics.json"
awk '/"ball_peak_mm":/ {ok=($2+0>0 && $2+0<20)} END {exit !ok}' "$root/stick/metrics.json"
"$exe" drive --headless --controller dagger41 --terrain arena --inputs reference/drive-dagger \
    --duration-s 60 --out "$root/joint"
grep -q '"controller": "dagger41"' "$root/joint/manifest.json"
grep -q '"end": "time"' "$root/joint/metrics.json"
awk '/"ball_peak_mm":/ {ok=($2+0>0 && $2+0<11)} END {exit !ok}' "$root/joint/metrics.json"
"$exe" replay --verify --run "$root/joint" --out "$root/joint-verify"
cmp "$root/joint/replay.bin" "$root/joint-verify/rerun/replay.bin"
# A stationary user can see low-frequency tray movement even if the ball is near center.
mkdir "$root/still"
head -2 reference/rl-v41/idle/inputs.csv > "$root/still/inputs.csv"
"$exe" drive --headless --controller dagger41-quiet --terrain arena --inputs "$root/still" \
    --duration-s 12 --out "$root/quiet"
grep -q '"controller": "dagger41-quiet"' "$root/quiet/manifest.json"
grep -q '"end": "time"' "$root/quiet/metrics.json"
awk -F, 'NR==1 {for(i=1;i<=NF;i++) col[$i]=i; next}
    $1>=4000000 {
        p=$(col["q_pitch"]); r=$(col["q_roll"])
        x=$(col["ball_x"]); y=$(col["ball_y"])
        sp+=p; sr+=r; pp+=p*p; rr+=r*r; ball+=x*x+y*y; n++
    }
    END {
        if(!col["q_pitch"] || !col["q_roll"] || !col["ball_x"] || !col["ball_y"] || n!=8000) exit 1
        a=0.1*atan2(0,-1)/180
        if(pp/n-(sp/n)^2>a*a || rr/n-(sr/n)^2>a*a || ball/n>0.002^2) exit 1
    }' "$root/quiet/telemetry.csv"
"$exe" replay --verify --run "$root/quiet" --out "$root/quiet-verify"
cmp "$root/quiet/replay.bin" "$root/quiet-verify/rerun/replay.bin"
printf 't_us,wall_us,action,forward,yaw,rate\n0,0,0,0,0,0\n100000,0,0,1,0,0\n1000000,0,0,0,0,0\n' > "$root/inputs.csv"
for policy in ppo41 ppo41-quiet; do
    "$exe" drive --headless --controller "$policy" --inputs "$root" --duration-s 2 --out "$root/$policy"
    grep -q '"controller": "'"$policy"'"' "$root/$policy/manifest.json"
    grep -q '7be57dc41dea00cf9d03699985293e748e1f8b484445167503bd4bd8a203c30c' "$root/$policy/manifest.json"
    "$exe" replay --verify --run "$root/$policy" --out "$root/$policy-verify"
    cmp "$root/$policy/replay.bin" "$root/$policy-verify/rerun/replay.bin"
done
grep -q rest_feedback "$root/ppo41-quiet/manifest.json"
if grep -q rest_feedback "$root/ppo41/manifest.json"; then exit 1; fi
