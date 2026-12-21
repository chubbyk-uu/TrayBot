#!/usr/bin/env bash
# 从仓库根目录恢复运行环境。默认不修改系统包，不下载实验数据。
set -Eeuo pipefail
cd "$(dirname "$0")/TrayBot-C"
gui=0 reports=0 apt=0
for flag in "$@"; do
    case "$flag" in
        --gui) gui=1 ;;
        --reports) reports=1 ;;
        --apt) apt=1 ;;
        --help|-h) echo "bash restore.sh [--apt] [--gui] [--reports]"; exit 0 ;;
        *) echo "未知参数 $flag" >&2; exit 2 ;;
    esac
done
jobs=${TB_COMPILE_JOBS:-4}
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || { echo 'TB_COMPILE_JOBS 应为正整数' >&2; exit 2; }
if ((apt)); then
    packages=(build-essential cmake ninja-build libeigen3-dev nlohmann-json3-dev libgtest-dev
              libssl-dev ca-certificates curl python3 pkg-config)
    if ((gui)); then
        packages+=(libglfw3-dev libgl1-mesa-dev libpng-dev libsdl2-dev fonts-noto-cjk fonts-lato ffmpeg)
    fi
    sudo apt-get update
    sudo apt-get install -y "${packages[@]}"
fi
mkdir -p ../logs
logs="$(mktemp -d "$PWD/../logs/restore-XXXXXXXX")"
echo "构建与测试日志位于 $logs"
trap 'echo "复原中断，请检查 $logs" >&2' ERR
sha256sum --check --quiet reference/baseline.sha256
deps=()
if ((gui)); then deps+=(--gui); fi
bash tools/deps.sh "${deps[@]}" >"$logs/deps.log" 2>&1
build_traybot() {
    local folder="$1" graphics="$2"
    cmake -S . -B "$folder" -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
        -DTB_COMPILE_JOBS="$jobs" -DTRAYBOT_GUI="$graphics" -DTRAYBOT_CORE_ONLY=OFF -DMUJOCO_ROOT="$PWD/.deps/mujoco-4.2.0" \
        >"$logs/$folder-configure.log" 2>&1
    cmake --build "$folder" --parallel "$jobs" >"$logs/$folder.log" 2>&1
    ctest --test-dir "$folder" --output-on-failure >"$logs/$folder-tests.log" 2>&1
    tail -n 3 "$logs/$folder-tests.log"
}
build_traybot build OFF
if ((gui)); then build_traybot build-ui ON; fi
if ((reports)); then
    python3 tools/restore_reports.py
    python3 tools/reproduce.py audit >"$logs/audit.log" 2>&1
    tail -1 "$logs/audit.log"
fi
echo "已完成。进入 TrayBot-C 后运行 ./build/traybot --help"
