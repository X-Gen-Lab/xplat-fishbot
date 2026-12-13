#!/usr/bin/env bash
# Exercise the production startup and worker with no attached target or SDK.
set -euo pipefail
ulimit -c 0
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
flags=(-std=c99 -Wall -Wextra -Werror -pedantic -O2
       -fsanitize=undefined -fno-sanitize-recover=all
       -Isrc/app -Icomponents/{control,motion,panel,sensing}/include)
gcc "${flags[@]}" src/app/mapping.c tests/app/mapping_test.c -o "$work/map"
"$work/map"

# Substitute only SDK declarations. The real app, mailbox, and controller run.
mkdir "$work/freertos"
for header in esp_heap_caps esp_log esp_timer xp_devices xp_idf_io \
              freertos/FreeRTOS freertos/task; do
    printf '#include "mock_sdk.h"\n' > "$work/$header.h"
done
mapfile -t sources < <(python3 -B -c '
import json
from pathlib import Path
for name in json.loads(Path("src/component.json").read_text())["sources"]:
    print("src/" + name)
')
for mode in local ros mobile; do
    defs=()
    if [[ $mode = ros ]]; then defs=(-DFISHBOT_ROS=1); fi
    if [[ $mode = mobile ]]; then defs=(-DFISHBOT_MOBILE=1); fi
    gcc "${flags[@]}" "${defs[@]}" -I"$work" -Itests/app -Iports/esp_idf/include \
        "${sources[@]}" components/control/{control,estimate}.c \
        components/motion/motion.c tests/app/startup_test.c -lm -o "$work/$mode"
    for fault in none observe usb drive close i2c gpio prepare sensors worker cleanup \
                 timer-create timer-start timer-delete skipped timeout \
                 off partial cycle-wrap publish-late late-rewind copy-late copy-rewind; do
        "$work/$mode" "$fault"
    done
    echo "PASS $mode startup, ownership, missed releases, stale snapshots and revocation"
done
