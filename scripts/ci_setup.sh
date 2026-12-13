#!/usr/bin/env bash
# Networked dependency preparation for disposable GitHub-hosted runners.
set -euo pipefail
: "${RUNNER_TEMP:?}" "${GITHUB_ENV:?}" "${GITHUB_PATH:?}"
cache="$HOME/.cache/fishbot"
mkdir -p "$cache"
kind=${1:?platform, local, mobile, microros, hybrid, ros, agent, or package}

if [[ $kind = platform || $kind = local || $kind = microros || $kind = mobile || $kind = hybrid || $kind = package ]]; then
    xplat="$RUNNER_TEMP/xplat"
    revision=$(python3 -c 'import json;print(json.load(open("dependencies/xplat.lock.json"))["revision"])')
    git init -q "$xplat"
    git -C "$xplat" fetch --depth=1 --no-tags https://github.com/X-Gen-Lab/xplat.git "$revision"
    git -C "$xplat" checkout -q --detach FETCH_HEAD
    test "$(git -C "$xplat" rev-parse HEAD)" = "$revision"
    echo "XPLAT=$xplat" >> "$GITHUB_ENV"
    if [[ $kind = platform ]]; then exit 0; fi
fi

if [[ $kind != local && $kind != mobile ]]; then
    deb="$RUNNER_TEMP/ros2-apt-source.deb"
    curl -fsSL --retry 3 -o "$deb" \
        https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.2.0/ros2-apt-source_1.2.0.jammy_all.deb
    echo "767884cf4ed03116b9d64438930a832ed854147ae435279a7924dfdf60f94433  $deb" | sha256sum -c
    sudo dpkg -i "$deb"
    sudo apt-get update -qq
    packages=(build-essential cmake python3-colcon-common-extensions python3-empy python3-lark python3-numpy python3-pip
              python3-catkin-pkg-modules python3-jsonschema python3-yaml python3-setuptools
              ros-humble-ros-base ros-humble-rosidl-default-generators)
    if [[ $kind = ros ]]; then
        # Request Jammy's libunwind-dev explicitly so apt resolves the runner's
        # competing LLVM development provider before installing glog for SLAM.
        packages+=(libunwind-dev libboost-serialization-dev libboost-thread-dev
                   ros-humble-robot-state-publisher ros-humble-tf2-ros-py
                   ros-humble-diagnostic-msgs ros-humble-nav2-bringup
                   ros-humble-slam-toolbox ros-humble-launch-ros)
    elif [[ $kind = agent ]]; then
        packages+=(libspdlog-dev libssl-dev)
    fi
    sudo apt-get install -y --no-install-recommends "${packages[@]}"
    if [[ $kind = ros ]]; then exit 0; fi
    python3 -B scripts/restore.py "$cache/ros" --fetch
    echo "CACHE=$cache/ros" >> "$GITHUB_ENV"
    if [[ $kind = agent ]]; then exit 0; fi
else
    sudo apt-get update -qq
fi

if [[ $kind = mobile || $kind = hybrid || $kind = package ]]; then
    python3 -B scripts/restore.py "$cache/ros" --fetch --mdns
    echo "CACHE=$cache/ros" >> "$GITHUB_ENV"
fi

sudo apt-get install -y --no-install-recommends cmake ninja-build \
    libslirp0 libglib2.0-0 libpixman-1-0 libsdl2-2.0-0 libgcrypt20
sdk="$cache/esp-idf"
if [[ ! -e $sdk ]]; then
    git clone --depth=1 -b v5.5.6 --recurse-submodules --shallow-submodules -j 4 \
        https://github.com/espressif/esp-idf.git "$sdk"
fi
revision=$(python3 -c 'import json;print(json.load(open("boards/fishbot_4wd_v2/target.json"))["config"]["sdk_commit"])')
test "$(git -C "$sdk" rev-parse HEAD)" = "$revision"
test -z "$(git -C "$sdk" status --porcelain --ignore-submodules=none)"
export IDF_TOOLS_PATH="$cache/tools"
mkdir -p "$IDF_TOOLS_PATH"
constraints="$IDF_TOOLS_PATH/espidf.constraints.v5.5.txt"
if [[ ! -f $constraints ]]; then
    curl -fsSL --retry 3 -o "$constraints" https://dl.espressif.com/dl/esp-idf/espidf.constraints.v5.5.txt
fi
echo "37f5a6814195f23c3b0d802921857a2e30d9981783b7ce5b906b0a9ba5d5a253  $constraints" | sha256sum -c
venv="$RUNNER_TEMP/idf-python"
python3 -m venv "$venv"
py="$venv/bin/python"
grep -E '^(setuptools|wheel|packaging|pip)==' dependencies/idf-python.lock > "$RUNNER_TEMP/bootstrap.txt"
for req in "$RUNNER_TEMP/bootstrap.txt" dependencies/idf-python.lock; do
    "$py" -I -m pip install --no-build-isolation --no-deps --require-hashes -r "$req"
done
"$py" -I -m pip check
"$py" -I -m pip install --no-index --no-deps -c "$constraints" -r "$sdk/tools/requirements/requirements.core.txt"
"$py" "$sdk/tools/idf_tools.py" install xtensa-esp-elf qemu-xtensa esp-rom-elfs
echo "$venv/bin" >> "$GITHUB_PATH"
for tool in "$IDF_TOOLS_PATH"/tools/{xtensa-esp-elf/*/xtensa-esp-elf,qemu-xtensa/*/qemu}/bin; do
    test -d "$tool"
    echo "$tool" >> "$GITHUB_PATH"
done
rom=("$IDF_TOOLS_PATH"/tools/esp-rom-elfs/*)
test -d "${rom[0]}"
{
    echo "IDF_PATH=$sdk"
    echo "IDF_TOOLS_PATH=$IDF_TOOLS_PATH"
    echo "IDF_PYTHON_ENV_PATH=$venv"
    echo "ESP_ROM_ELF_DIR=${rom[0]}/"
} >> "$GITHUB_ENV"
