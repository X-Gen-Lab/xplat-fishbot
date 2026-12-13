#!/usr/bin/env bash
set -euo pipefail
# Accept an IDF build directory or an XPlat current directory. Never opens serial ports.
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
python3 -B "$(dirname "$0")/flash.py" "$1" "$work/flash.bin"
rc=0
qemu-system-xtensa --version
# Advance by guest instructions and idle time, independently of host sleeps.
timeout 10 qemu-system-xtensa -machine esp32s3 -icount shift=3,align=off,sleep=off \
  -nographic -no-reboot -drive file="$work/flash.bin",if=mtd,format=raw </dev/null >"$work/run.log" 2>&1 || rc=$?
cat "$work/run.log"
test "$rc" = 124
python3 -B "$(dirname "$0")/image_check.py" --qemu "$work/run.log"
