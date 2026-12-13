#!/usr/bin/env bash
# Build the locked micro-ROS client for the host and exercise session.c.
set -eo pipefail
ulimit -c 0
unset PYTHONOPTIMIZE
root=$(cd "$(dirname "$0")/.." && pwd)
out=$(realpath -m "${1:?new output directory}")
agent=$(realpath "${2:?MicroXRCEAgent installation prefix}")
cache=$(realpath "${3:?locked source cache}")
[[ ! -e "$out" && -x "$agent/bin/MicroXRCEAgent" ]]
mkdir -p "$out/extra_ros_packages"
cd "$out"
export PATH=/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 GIT_ALLOW_PROTOCOL=''
unset LD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH ROS_DISTRO
cp -r "$root/ros2/src/fishbot_interfaces" extra_ros_packages/
python3 "$root/scripts/restore.py" "$cache" --stage "$out"
comp="$out/components/micro_ros_espidf_component"
(
    cd "$comp/micro_ros_dev"
    colcon build --merge-install --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
    cd ../micro_ros_src
    source ../micro_ros_dev/install/local_setup.bash
    # Jammy puts Python generators in install/local. They are consumed
    # during this same merged build before the final setup hook exists.
    pyver=$(python3 -c 'import sys; print("python%d.%d" % sys.version_info[:2])')
    export PYTHONPATH="$PWD/install/local/lib/$pyver/dist-packages:$PWD/install/lib/$pyver/site-packages${PYTHONPATH:+:$PYTHONPATH}"
    colcon build --merge-install --packages-ignore-regex='.*_cpp' \
        --metas "$comp/colcon.meta" "$root/integrations/microros/app-colcon.meta" \
        --cmake-args --no-warn-unused-cli -DTHIRDPARTY=ON -DBUILD_SHARED_LIBS=OFF \
        -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_STANDARD=11 \
        -DPython3_EXECUTABLE=/usr/bin/python3
)
inc="$comp/micro_ros_src/install/include"
flags=(-I"$inc")
for folder in "$inc"/*; do flags+=(-I"$folder"); done
mkdir -p shim/freertos
printf '#include <stdint.h>\nint64_t esp_timer_get_time(void);\n' > shim/esp_timer.h
printf '#include <stddef.h>\nvoid esp_fill_random(void*, size_t);\n' > shim/esp_random.h
printf 'void vTaskDelay(unsigned);\n' > shim/freertos/task.h
touch shim/freertos/FreeRTOS.h
gcc -std=gnu11 -Wall -Wextra -Werror -Ishim -I"$root/src/app" \
    -I"$root"/components/{control,motion,sensing,panel}/include \
    -I"$root/integrations/microros/main" "${flags[@]}" \
    "$root/tests/microros/loopback.c" "$root/integrations/microros/main/session.c" \
    "$root"/components/{motion,control}/*.c -Wl,--start-group \
    "$comp"/micro_ros_src/install/lib/*.a -Wl,--end-group -lm -lpthread -o client
(
    source /opt/ros/humble/setup.bash
    colcon build --base-paths extra_ros_packages --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
)
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$root/tests/microros/loopback.xml"
LD_LIBRARY_PATH="$agent/lib" "$agent/bin/MicroXRCEAgent" udp4 -p 8888 > agent.log 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
sleep 1
kill -0 "$pid"
(
    source /opt/ros/humble/setup.bash
    source install/local_setup.bash
    python3 "$root/tests/microros/agent_peer.py" ./client
) 2>&1 | tee peer.log || { cat client.log >&2; exit 1; }
cat client.log
python3 "$root/scripts/agent_result.py" peer.log client.log
