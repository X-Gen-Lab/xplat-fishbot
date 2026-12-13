#!/usr/bin/env bash
# Link the actual sensor owner, renderer and decoder against fake SDK devices.
set -euo pipefail
ulimit -c 0
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
mkdir "$work"/{freertos,driver,esp_adc,soc}
for header in soc/sens_reg driver/{i2c_master,gpio,rmt_rx} esp_log esp_timer esp_rom_sys \
              esp_adc/{adc_cali,adc_cali_scheme,adc_oneshot} \
              xp_idf_io freertos/{FreeRTOS,queue,task}; do
    printf '#include "mock_sdk.h"\n' > "$work/$header.h"
done
gcc -std=c99 -Wall -Wextra -Werror -pedantic -O2 \
    -fsanitize=undefined -fno-sanitize-recover=all \
    -I"$work" -Itests/sensors -Iports/esp_idf/{include,private} \
    -Icomponents/{motion,control,sensing,panel}/include \
    tests/sensors/sensor_test.c ports/esp_idf/sensors.c \
    components/sensing/sensing.c components/panel/{panel,render}.c \
    -lm -o "$work/owner"
cases=(normal mpu bad-id configure frame stale no-bus no-led led \
       usb adc-fail adc-absent adc-floating adc-cal adc-drop adc-gap adc-clip \
       task queue sensor-queue line direction channel callback enable delete \
       timeout disable reenable reset late noise full overflow zero near \
       receive high low handle probe delay drive-fault fault)
for case_name in "${cases[@]}"; do
    "$work/owner" "$case_name"
done
for ((packet=1;packet<=74;packet++)); do
    "$work/owner" oled "$packet"
done
echo "PASS sensor task: ${#cases[@]} cases, 74 failed OLED writes, shared I2C"
