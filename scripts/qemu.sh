#!/usr/bin/env bash
set -euo pipefail
# Accept an IDF build directory or an XPlat current directory. Never opens serial ports.
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
python3 -B "$(dirname "$0")/flash.py" "$1" "$work/flash.bin"
# ESP32-S3 virtual eFuse blocks 0 and 1 are each 24 bytes. Set only
# BLK_VERSION_MAJOR (block 2, bit 128) to ADC calibration format 1. The
# IDF constructor otherwise waits on a conversion that QEMU cannot finish.
python3 -B - "$work/efuse.bin" <<'PY'
from pathlib import Path
import sys

image = bytearray(1024)
image[24 + 24 + 128 // 8] = 1
Path(sys.argv[1]).write_bytes(image)
PY
rc=0
qemu-system-xtensa --version
# Advance by guest instructions and idle time, independently of host sleeps.
timeout 10 qemu-system-xtensa -machine esp32s3 -icount shift=3,align=off,sleep=off \
  -drive file="$work/efuse.bin",if=none,format=raw,id=efuse \
  -global driver=nvram.esp32s3.efuse,property=drive,value=efuse \
  -nographic -no-reboot -drive file="$work/flash.bin",if=mtd,format=raw </dev/null >"$work/run.log" 2>&1 || rc=$?
cat "$work/run.log"
test "$rc" = 124
python3 -B "$(dirname "$0")/image_check.py" --qemu "$work/run.log"
