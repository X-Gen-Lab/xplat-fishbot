#!/usr/bin/env bash
# Standalone localhost ROS graph, without hardware, Agent or Wi-Fi.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-$(mktemp -d)}
mkdir -p "$out"
[[ -z "$(ls -A "$out")" ]] || { echo "Expected empty ROS output" >&2; exit 1; }
cd "$out"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=${FISHBOT_ROS_DOMAIN:-81} ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
[[ "$ROS_DOMAIN_ID" =~ ^([1-9][0-9]?|10[01])$ ]] || {
  echo "Use an isolated ROS domain from 1 to 101" >&2; exit 1;
}
ros2 pkg prefix nav2_bringup
ros2 pkg prefix slam_toolbox
colcon build --base-paths "$root/ros2/src" --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
python3 - <<'PY'
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_packages_with_prefixes

with Path('ros-packages.tsv').open('w', encoding='utf-8') as output:
    print('name\tversion\tpackage_xml_sha256', file=output)
    for name, prefix in sorted(get_packages_with_prefixes().items()):
        manifest = Path(prefix) / 'share' / name / 'package.xml'
        if not manifest.is_file():
            raise ValueError(f'Missing installed package manifest for {name}')
        data = manifest.read_bytes()
        version = ET.fromstring(data).findtext('version')
        print(name, version, hashlib.sha256(data).hexdigest(), sep='\t', file=output)
        if name in {'nav2_bringup', 'slam_toolbox', 'rclpy', 'rclcpp', 'rosidl_default_generators',
                    'rmw_fastrtps_cpp', 'robot_state_publisher', 'fishbot_interfaces', 'fishbot_bringup'}:
            print(name, version)
PY
ros2 interface show fishbot_interfaces/msg/Feedback
ros2 launch fishbot_bringup robot.launch.py --show-args
python3 "$root/tests/ros2/bridge_test.py"
for suite in virtual ros navigation; do
    python3 "$root/tests/ros2/${suite}_test.py" 2>&1 | tee "$suite.log"
    if grep -E 'process has died|Traceback \(most recent call last\)' "$suite.log"; then
        echo "Failed ROS child in $suite" >&2
        exit 1
    fi
done
if ! grep -Eq 'virtual_slam-[0-9]+.*process has finished cleanly' navigation.log; then
    echo "Missing clean SLAM exit" >&2
    exit 1
fi
echo "PASS ros-packages.tsv $(sha256sum ros-packages.tsv | cut -d' ' -f1)"
echo "PASS Humble bridge, diagnostics, simulation and navigation"
