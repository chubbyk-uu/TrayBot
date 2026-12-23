#!/usr/bin/env bash
# Isolated diagnostic only, with no change to the frozen build or formal scores.
set -euo pipefail
dest=$1/tiny
mkdir "$dest"
mkdir "$dest/reference"
cp -R CMakeLists.txt include src rl "$dest/"
cp reference/control.hpp "$dest/reference/"
sed -i 's/mu = net.mean(x);/auto input = x; for (auto \&v : input) if (std::abs(v) < 1e-30f) v = 0; mu = net.mean(input);/' "$dest/rl/outer61.hpp"
grep -q 'net.mean(input)' "$dest/rl/outer61.hpp"
cmake -S "$dest" -B "$dest/build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DTRAYBOT_RL=ON \
    -DBUILD_TESTING=OFF -DMUJOCO_ROOT="$PWD/.deps/mujoco-4.2.0" \
    -DPython_EXECUTABLE="$(command -v python)" -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"
cmake --build "$dest/build" --target traybot_rl --parallel
