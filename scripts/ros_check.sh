#!/usr/bin/env bash
# Standalone localhost ROS graph, without hardware, Agent or Wi-Fi.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-$(mktemp -d)}
mkdir -p "$out"
[[ -z "$(ls -A "$out")" ]] || { echo "Expected empty ROS output" >&2; exit 1; }
cd "$out"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=81 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
colcon build --base-paths "$root/ros2/src" --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 interface show fishbot_interfaces/msg/Feedback
ros2 launch fishbot_bringup robot.launch.py --show-args
python3 "$root/tests/ros2/bridge_test.py"
python3 "$root/tests/ros2/ros_test.py"
