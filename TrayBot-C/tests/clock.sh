#!/usr/bin/env bash
# Exercise a backward CLOCK_REALTIME step inside this process only.
set -euo pipefail
mkdir -p run
dir=$(mktemp -d run/test-clock-XXXXXXXX)
trap 'rm -r -- "$dir"' EXIT
LD_PRELOAD="$2" "$1" demo --headless --controller mpc21 --speed 5 --out "$dir/live"
"$1" replay --run "$dir/live" --verify --out "$dir/verified"
grep -Eq '"log_frames": 16000,' "$dir/live/metrics.json"
grep -Fq '"first_difference": null' "$dir/verified/replay.json"
