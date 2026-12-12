#!/usr/bin/env bash
# Never download, write to a board or reuse a partially populated stage.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
mode=$1
platform=$(realpath "$2")
work="$root/build/$mode"
case "$mode" in
  local|microros) ;;
  *) echo 'usage: bash scripts/build.sh local|microros XPLAT [CACHE]' >&2; exit 2;;
esac
[[ ! -e "$work" && ! -L "$work" && ! -L "$root/build" ]] || {
  echo "Use a fresh output directory: $work" >&2; exit 1;
}
cd "$root"
export PYTHONDONTWRITEBYTECODE=1 GIT_ALLOW_PROTOCOL='' IDF_COMPONENT_MANAGER=0
sdk=$(realpath "${IDF_PATH:?export IDF_PATH}")
py=$(realpath -s "${IDF_PYTHON_ENV_PATH:?set IDF_PYTHON_ENV_PATH}/bin/python")
revision=$(python3 -c 'import json;print(json.load(open("boards/fishbot_4wd_v2/target.json"))["config"]["sdk_commit"])')
[[ $(git -C "$sdk" rev-parse HEAD) == "$revision" ]] || {
  echo "Expected ESP-IDF $revision" >&2; exit 1;
}
[[ -z "$(git -C "$sdk" status --porcelain --ignore-submodules=none)" ]] || {
  echo "Dirty ESP-IDF checkout" >&2; exit 1;
}
python3 -B scripts/check_reference.py
mkdir -p build
if [[ "$mode" == local ]]; then
  python3 -B scripts/prepare.py "$platform"
  export PATH="$IDF_PYTHON_ENV_PATH/bin:$PATH"
  python3 "$platform/xplat.py" configure --project project.json --out-dir "$work"
  python3 "$platform/xplat.py" build --project project.json --out-dir "$work" --locked
  python3 "$platform/xplat.py" verify --out-dir "$work"
  python3 -B scripts/image_check.py local
  sha256sum "$work/current"/app.{bin,elf}
  exit 0
fi
xtensa=$(dirname "$(command -v xtensa-esp-elf-gcc)")
stage=$work
python3 -B scripts/prepare.py "$platform" --stage "$stage"
python3 -B scripts/restore.py "${3:?missing cache}" --stage "$stage"
unset VIRTUAL_ENV ROS_DISTRO AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
export IDF_COMPONENT_MANAGER=0 PYTHONNOUSERSITE=1
export PATH="$xtensa:/usr/bin:/bin"
export CMAKE_BUILD_PARALLEL_LEVEL=6
component="$stage/components/micro_ros_espidf_component"
(
  cd "$component/micro_ros_dev"
  colcon build --merge-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=gcc
)
cd "$stage"
cmake -GNinja -S . -B build -DPYTHON="$py" -DIDF_TARGET=esp32s3 -DSDKCONFIG_DEFAULTS="idf.defaults;defaults"
test -s "$component/libmicroros.a"
test -s "$component/include/fishbot_interfaces/fishbot_interfaces/msg/feedback.h"
cmake --build build --parallel 8
python3 -B "$root/scripts/image_check.py" microros
sha256sum "$component/libmicroros.a" build/fishbot_v2.bin build/fishbot_v2.elf build/fishbot_v2.map
