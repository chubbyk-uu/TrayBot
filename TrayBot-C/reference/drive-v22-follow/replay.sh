#!/usr/bin/env bash
# 从 TrayBot-C 目录运行，W 指向本次驾驶复核的输出目录。
set -euo pipefail
: "${W:?set W to the experiment directory}"
export W
export LD_LIBRARY_PATH="$PWD/.deps/mujoco-4.2.0/lib:${LD_LIBRARY_PATH:-}"
A=reference/drive-v22-sport
for dt in 500 1000; do
  for mode in logged available; do
    d="$W/$mode-$dt"
    mkdir -p "$d"
    cp "$A/manifest.json" "$d"
    gzip -dc "$A/inputs.csv.gz" >"$d/inputs.csv"
    gzip -dc "$A/mpc.csv.gz" >"$d/mpc.csv"
    if test "$mode" = available; then sed -i '/,no_measurement,/s/,0$/,1/' "$d/mpc.csv"; fi
    echo "{\"log_frames\":$((64272000/dt))}" >"$d/metrics.json"
  done
done
g++ -std=c++20 -O3 -DNDEBUG -DmjUSEPLATFORMSIMD -Iinclude -Ireference \
  -I.deps/mujoco-4.2.0/include -isystem /usr/include/eigen3 \
  reference/drive-v22-follow/replay.cpp build/CMakeFiles/traybot.dir/src/run.cpp.o \
  build/libtb_{eval,sim,core}.a .deps/mujoco-4.2.0/lib/libmujoco.so.4.2.0 -lcrypto -o "$W/replay"
for base in 1984 2016; do
 for flag in 0 2048 4096 6144 16384 18432 8192 10240; do
  for mode in logged available; do
   for dt in 500 1000; do
    echo "$mode $dt $((base+flag))"
   done
  done
 done
done | xargs -P 5 -n3 bash -c '"$W/replay" "$W/$1-$2" "$2" "$3" "$W/stick-$1-$2-$3"' _
