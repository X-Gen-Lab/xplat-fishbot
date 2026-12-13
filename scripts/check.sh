#!/usr/bin/env bash
# Run without SDK, or add a checked XPlat checkout for export and host replay.
set -euo pipefail
ulimit -c 0
unset PYTHONOPTIMIZE
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
python3 -B scripts/layout.py
python3 -B scripts/check_reference.py
python3 -B tests/profile_test.py
python3 -B tests/build_test.py
python3 -B tests/acceptance/check_bench.py
flags=(-std=c99 -Wall -Wextra -Werror -pedantic -O2
       -fsanitize=undefined -fno-sanitize-recover=all)
inc=(-Icomponents/{motion,control,sensing,panel}/include)
for name in motion sensing control panel; do
    dirs=(-Icomponents/"$name"/include)
    case "$name" in
        control) dirs+=(-Icomponents/motion/include);;
        panel) dirs+=(-Icomponents/{motion,control,sensing}/include);;
    esac
    for src in components/"$name"/*.c; do
        gcc "${flags[@]}" "${dirs[@]}" -c "$src" -o "$work/$(basename "$src").o"
    done
done
test_c() {
    gcc "${flags[@]}" "${inc[@]}" "$@" -lm -o "$work/test"
    "$work/test"
}
for test in test_motion qa planner; do
    test_c "$work/motion.c.o" "tests/motion/$test.c"
done
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -fsanitize=undefined \
    -Icomponents/motion/include tests/motion/consumer.cpp "$work/motion.c.o" \
    -lm -o "$work/consumer"
"$work/consumer"
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -fsanitize=undefined \
    -fno-sanitize-recover=all "${inc[@]}" -Isimulation tests/control/virtual_time_test.cpp \
    "$work"/{control,estimate,motion}.c.o -lm -o "$work/virtual-time"
"$work/virtual-time"
test_c "$work"/{control,estimate,motion,sensing}.c.o tests/control/control_test.c
test_c "$work"/{control,estimate,motion}.c.o tests/control/estimate_test.c
test_c "$work"/{panel,render,sensing}.c.o tests/panel/panel_test.c
python3 -B scripts/preview.py "$work/pixels"
mkdir "$work/driver" "$work/soc"
for file in driver/gpio driver/mcpwm_prelude driver/pulse_cnt esp_timer \
            esp_rom_sys soc/soc_caps; do
    printf '#include "mock_idf.h"\n' > "$work/$file.h"
done
test_c -Iports/esp_idf/include -Iports/esp_idf/private -Itests/esp_idf \
       -I"$work" -DSOC_MCPWM_GROUPS=2 -DSOC_MCPWM_OPERATORS_PER_GROUP=2 \
       -DSOC_PCNT_UNITS_PER_GROUP=4 ports/esp_idf/drive.c tests/esp_idf/driver_test.c
bash tests/app/check.sh
bash tests/mobile/check.sh
bash tests/esp_idf/mobile.sh
bash tests/sensors/check.sh
bash tests/microros/check.sh
python3 -B tests/layout_test.py
if [[ $# -gt 0 ]]; then
    python3 -B scripts/prepare.py "$1" --stage "$work/idf"
    if python3 -B scripts/prepare.py "$1" --stage "$work/idf" >"$work/log" 2>&1; then
        exit 1
    fi
    grep -F 'stage must be new' "$work/log"
    python3 -B scripts/replay.py "$1"
fi
echo "PASS FishBot software checks"
