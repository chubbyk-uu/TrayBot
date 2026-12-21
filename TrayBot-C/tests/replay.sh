#!/usr/bin/env bash
# D250 closed loop, integrity checks and MPC row validation on disposable data.
set -euo pipefail
exe=$1
mkdir -p run
root=$(mktemp -d run/check-replay-XXXXXXXX)
trap 'rm -r -- "$root"' EXIT
function expect_rejection() {
    local rc=0
    "$@" || rc=$?
    test "$rc" = 2
}
ln -s "$PWD/results" "$root/alias"
expect_rejection "$exe" check --out "$root/alias/forbidden-$$"
expect_rejection "$exe" check --out "$root/alias/forbidden-$$///"
"$exe" check --out "$root/valid///" > "$root/check.log"
grep -Fqx "output=\"$root/valid\"" "$root/check.log"
test -s "$root/valid/model.xml"
expect_rejection "$exe" check --out "$root/valid/"
expect_rejection "$exe" road --controller mpc --control-study allocation --out "$root/not21"
expect_rejection "$exe" road --controller mpc21 --control-study allocation --control-study pivot --out "$root/two"
for study in allocation pivot coupled; do
    "$exe" road --headless --controller mpc21 --control-study "$study" --stabilization recovery \
        --terrain route --grade-deg 12 --relief-mm 20 --length-m 6 --target-mps 1.2 --out "$root/$study"
    grep -Fq "\"control_study\": \"$study\"" "$root/$study/metrics.json"
    "$exe" replay --verify --run "$root/$study" --out "$root/verify-$study"
    grep -Fq "\"control_study\": \"$study\"" "$root/verify-$study/rerun/metrics.json"
done
for dt in 1 0.5; do
    src=$root/trial-$dt
    "$exe" road --headless --controller mpc21 --terrain route --grade-deg 12 --relief-mm 20 \
        --length-m 6 --target-mps 1.2 --dt-ms "$dt" --out "$src"
    grep -q '"hardware": "d250"' "$src/metrics.json"
    grep -q '"sensor_version": 2' "$src/metrics.json"
    "$exe" replay --verify --run "$src" --out "$root/verified-$dt"
done
cp "$src/metrics.json" "$root/metrics"
for key in inputs_sha256 mpc_sha256; do
    sed "/\"$key\":/d" "$root/metrics" > "$src/metrics.json"
    expect_rejection "$exe" replay --verify --run "$src" --out "$root/no-$key"
done
cp "$root/metrics" "$src/metrics.json"
printf '\n' >> "$src/inputs.csv"
expect_rejection "$exe" replay --verify --run "$src" --out "$root/changed-input"
truncate -s -1 "$src/inputs.csv"
sed -i 's/"hardware": "d250"/"hardware": "base"/g' "$src/metrics.json"
expect_rejection "$exe" replay --verify --run "$src" --out "$root/changed-trial"
function update_recorded_digest() {
    local hash
    hash=$(sha256sum "$src/mpc.csv")
    sed -E "s/(\"mpc_sha256\": \")[^\"]+/\\1${hash%% *}/" "$root/metrics" > "$src/metrics.json"
}
cp "$root/metrics" "$src/metrics.json"
sed -i 's/$/\r/' "$src/mpc.csv"
expect_rejection "$exe" replay --verify --run "$src" --out "$root/changed-mpc"
update_recorded_digest
"$exe" replay --verify --run "$src" --out "$root/crlf"
cp "$src/mpc.csv" "$root/plans"
# Even with an updated file digest, a changed prediction must fail reintegration.
awk -F, 'BEGIN {OFS=","} NR==6 {$21="12.345"} {print}' "$root/plans" > "$src/mpc.csv"
update_recorded_digest
expect_rejection "$exe" replay --verify --run "$src" --out "$root/changed-prediction"
cp "$root/plans" "$src/mpc.csv"
sed -i '5d' "$src/mpc.csv"
update_recorded_digest
expect_rejection "$exe" replay --verify --run "$src" --out "$root/gap"
expect_rejection "$exe" road --terrain rough --target-mps 3 --yaw-radps 0.6 --mesh-mm 5 --mesh-y-mm 10 --out "$root/grid"
test ! -e "$root/grid"
expect_rejection "$exe" road --terrain groove --mesh-mm 0 --out "$root/zero"
expect_rejection "$exe" road --gimbal-tau-ms -5 --out "$root/lag"
expect_rejection "$exe" road --push-x-ns 100 --out "$root/push"
test ! -e "$root/zero" && test ! -e "$root/lag" && test ! -e "$root/push"
