#!/usr/bin/env bash
# Run both network and session owners with synthetic Wi-Fi, agent and clock.
set -euo pipefail
ulimit -c 0
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
mkdir -p "$work"/{freertos,lwip,rcl,rclc,rmw_microros,fishbot_interfaces/msg}
for header in esp_{event,log,netif,timer,wifi,wifi_default,random} \
              nvs nvs_flash freertos/{FreeRTOS,task} lwip/inet rcl/rcl \
              rclc/{rclc,executor} rmw_microros/rmw_microros; do
    printf '#include "mock_sdk.h"\n' > "$work/$header.h"
done
# Derive the host structs from the exact scalar and array fields on the wire.
python3 -B - "$work/fishbot_interfaces/msg" <<'PY'
import pathlib, re, sys
types = {'float32': 'float', 'float64': 'double', 'bool': 'bool',
         'uint8': 'uint8_t', 'uint32': 'uint32_t', 'uint64': 'uint64_t'}
for msg in pathlib.Path('ros2/src/fishbot_interfaces/msg').glob('*.msg'):
    name = re.sub('([a-z])([A-Z])', r'\1_\2', msg.stem).lower()
    lines = ['#include "mock_sdk.h"', 'typedef struct {']
    for line in msg.read_text().splitlines():
        line = line.partition('#')[0].strip()
        if line:
            spec, field = line.split()
            kind, bracket, length = spec.partition('[')
            lines.append(f'    {types[kind]} {field}{bracket}{length};')
    lines.append('} fishbot_interfaces__msg__' + msg.stem + ';')
    (pathlib.Path(sys.argv[1]) / (name + '.h')).write_text(
        '\n'.join(lines) + '\n')
PY
gcc -std=c99 -Wall -Wextra -Werror -pedantic -O2 -DFISHBOT_ROS=1 \
    -fsanitize=undefined -fno-sanitize-recover=all \
    -I"$work" -Itests/microros -Isrc/app -Iintegrations/microros/main \
    -Icomponents/{motion,control,sensing,panel}/include \
    tests/microros/owner_test.c integrations/microros/main/{network,session}.c \
    components/control/{control,estimate}.c components/motion/motion.c -lm -o "$work/link"
if (( $# )); then
    "$work/link" "$@"
    exit
fi
cases=0
run() {
    local group=$1
    shift
    for name in "$@"; do
        "$work/link" "$group" "$name" || {
            echo "FAIL micro-ROS task $group $name" >&2
            return 1
        }
        (( ++cases ))
    done
}
run live admit spin-loss resync sync-loss late slow backwards epoch jitter \
    fault old-fault snapshot-loss \
    stale previous old-msg expired clipped valid deny timeout publish spin \
    ping random retry reconnect waiting
run wifi flash open agent ssid wifi_key invalid blank short stack loop \
    netif attach defaults init disconnect got-ip storage mode config start task
run setup options rmw address discover support node publisher permits \
    commands executor on-permit on-drive sync
run cleanup end-executor end-commands end-permits end-publisher end-node \
    end-support end-options
run shutdown stop remove-ip remove-disconnect deinit clear
echo "PASS micro-ROS task: $cases host cases, synthetic network and clock"
