#!/usr/bin/env bash
# 官方归档校验后再解包。不改系统路径。
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p .deps
cd .deps
fetch() {
  local name=$1 url=$2 digest=$3 sentinel=$4
  if [[ -s "$sentinel" && -f "$name.ready" && $(<"$name.ready") == "$digest" ]]; then
    return
  fi
  if [[ ! -f $name.tar.gz ]] || ! echo "$digest  $name.tar.gz" | sha256sum --check --quiet; then
    local part
    part=$(mktemp "$name.XXXXXXXX.part")
    if ! curl -fLsS --proto '=https' --retry 3 --connect-timeout 15 --max-time 600 "$url" -o "$part" ||
       ! echo "$digest  $part" | sha256sum --check; then
      rm -f -- "$part"
      return 1
    fi
    mv -- "$part" "$name.tar.gz"
  fi
  tar -xzf "$name.tar.gz"
  test -s "$sentinel"
  printf '%s\n' "$digest" > "$name.ready"
}
fetch sdk https://github.com/google-deepmind/mujoco/releases/download/4.2.0/mujoco-4.2.0-linux-x86_64.tar.gz dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152 mujoco-4.2.0/lib/libmujoco.so.4.2.0
if [[ ${1:-} == --gui ]]; then
  fetch imgui https://codeload.github.com/ocornut/imgui/tar.gz/refs/tags/v1.91.9b 8e1bbc76c71d74fef2fb85db7e7ca8eba13d6a86623c54992b60162db554ffdb imgui-1.91.9b/imgui.cpp
  fetch implot https://codeload.github.com/epezent/implot/tar.gz/refs/tags/v0.16 961df327d8a756304d1b0a67316eebdb1111d13d559f0d3415114ec0eb30abd1 implot-0.16/implot.cpp
fi
