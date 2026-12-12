#!/usr/bin/env bash
# Recreate the isolated Linux Agent for integration tests, no system install.
set -euo pipefail
out=$(realpath -m "${1:?fresh build root}")
[[ ! -e "$out" ]]
mkdir -p "$out"
cd "$out"
git clone --depth 1 --branch v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git agent
test "$(git -C agent rev-parse HEAD)" = 73622810d984349b80bbac0ef55fc0b694d62222
cmake -S agent -B build -DUAGENT_USE_SYSTEM_LOGGER=ON -DUAGENT_P2P_PROFILE=OFF \
    -DCMAKE_INSTALL_PREFIX="$out/install"
cmake --build build --parallel 6
test "$(git -C build/fastdds/src/fastdds rev-parse HEAD)" = bfc231e20c259079cb477437ecdc1f1a5fbf4fb9
test "$(git -C build/fastcdr/src/fastcdr rev-parse HEAD)" = c7d99a809547c7a343d8e3b76122deff6cacd579
test "$(git -C build/foonathan_memory/src/foonathan_memory rev-parse HEAD)" = 0f0775770fd1c506fa9c5ad566bd6ba59659db66
cmake --install build
test -x "$out/install/bin/MicroXRCEAgent"
