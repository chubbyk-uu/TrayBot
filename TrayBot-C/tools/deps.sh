#!/usr/bin/env bash
# 官方归档校验后再解包。不改系统路径。
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p .deps
cd .deps
fetch() {
  local name=$1 url=$2 digest=$3
  if [[ ! -f $name.tar.gz ]]; then
    curl -fLsS --retry 3 "$url" -o "$name.part"
    mv "$name.part" "$name.tar.gz"
  fi
  echo "$digest  $name.tar.gz" | sha256sum --check
  tar -xzf "$name.tar.gz"
}
fetch sdk https://github.com/google-deepmind/mujoco/releases/download/4.2.0/mujoco-4.2.0-linux-x86_64.tar.gz dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152
if [[ ${1:-} == --gui ]]; then
  fetch imgui https://codeload.github.com/ocornut/imgui/tar.gz/refs/tags/v1.91.9b 8e1bbc76c71d74fef2fb85db7e7ca8eba13d6a86623c54992b60162db554ffdb
  fetch implot https://codeload.github.com/epezent/implot/tar.gz/refs/tags/v0.16 961df327d8a756304d1b0a67316eebdb1111d13d559f0d3415114ec0eb30abd1
fi
