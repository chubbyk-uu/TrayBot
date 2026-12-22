#!/usr/bin/env bash
# Keep ROS and its shared libraries out of the simulator process.
set -eo pipefail
cd "$(dirname "$0")/.."
ros_env() {
    export PATH=/usr/local/bin:/usr/bin:/bin RCUTILS_LOGGING_USE_STDOUT=0
    unset PYTHONPATH
    source "${TRAYBOT_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
}
if [[ ${1:-} == keys ]]; then
    shift
    ros_env
    exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/traybot/cmd_vel "$@"
fi
(
    ros_env
    cmake -S tools/ros2 -B build-ros2 -G Ninja -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
    cmake --build build-ros2 --parallel
)
[[ ${1:-} != build ]] || exit 0
exec ./build-ui/traybot drive --input ros2 "$@" < <(ros_env; exec ./build-ros2/traybot_twist)
