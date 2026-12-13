#!/usr/bin/env bash
# Drive boot settings, Wi-Fi events and registered HTTP handlers without a radio.
set -euo pipefail
cd "$(dirname "$0")/../.."
ulimit -c 0
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
mkdir "$work"/{freertos,lwip}
for h in esp_{attr,event,heap_caps,https_server,log,mac,netif,random,rom_crc,system,timer,wifi,wifi_default} \
         freertos/{FreeRTOS,task} lwip/{inet,sockets} nvs nvs_flash mdns; do
    printf '#include "mobile_sdk.h"\n' > "$work/$h.h"
done
for mode in mobile hybrid; do
    flags=()
    if [[ $mode = hybrid ]]; then flags=(-DFISHBOT_ROS=1); fi
    gcc -std=c99 -Wall -Wextra -Werror -pedantic -O2 -DFISHBOT_MOBILE=1 "${flags[@]}" \
        -fsanitize=undefined,address -no-pie -fno-sanitize-recover=all \
        -I"$work" -Itests/esp_idf -Isrc/app -Icomponents/{motion,control,sensing,panel}/include \
        -Iintegrations/{microros/main,mobile} tests/esp_idf/mobile_test.c \
        integrations/microros/main/network.c integrations/mobile/{codec,mobile,esp_settings,esp_server}.c \
        components/control/{control,estimate}.c components/{motion/motion,sensing/sensing}.c \
        -lm -o "$work/$mode"
    count=0
    for scenario in ap sta dev lost release stale deny config apchange power nvs corrupt rollback \
                    auth missing short unavailable badcert tls mdns retry pump busy manual mismatch conflict; do
        "$work/$mode" "$scenario"
        (( ++count ))
    done
    echo "PASS $mode $count host adapter scenarios (synthetic SDK, no radio or TLS implementation)"
done
python3 -B tests/esp_idf/assets_test.py
