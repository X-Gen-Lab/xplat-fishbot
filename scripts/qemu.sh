#!/usr/bin/env bash
set -euo pipefail
# Accept an IDF build directory or an XPlat current directory. Never opens serial ports.
cd "$1"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
if [ -f flash_args ]; then
  args=(@flash_args)
else
  test -f app.bin
  args=(0x0 bootloader.bin 0x8000 partition-table.bin 0x10000 app.bin)
fi
"${IDF_PYTHON_ENV_PATH:?}/bin/python" -m esptool --chip esp32s3 merge_bin -o "$work/flash.bin" --fill-flash-size 4MB "${args[@]}"
rc=0
qemu-system-xtensa --version
# Advance by guest instructions and idle time, independently of host sleeps.
timeout 10 qemu-system-xtensa -machine esp32s3 -icount shift=3,align=off,sleep=off \
  -nographic -no-reboot -drive file="$work/flash.bin",if=mtd,format=raw </dev/null >"$work/run.log" 2>&1 || rc=$?
cat "$work/run.log"
test "$rc" = 124
python3 - "$work/run.log" <<'PY'
import re,sys
if not __debug__:
    raise RuntimeError('QEMU checks require Python assertions')
s = open(sys.argv[1],errors="replace").read()
rows = re.findall(r'fishbot: n=(\d+) state=(\d+) reason=(\d+) disabled=(\d+) commissioned=(\d+)',s)
assert len(rows) >= 3 and int(rows[-1][0]) > 150, rows
assert all(d == '1' and c == '0' for _, _, _, d, c in rows)
assert all(st == '1' and reason == '0' for _,st,reason,_,_ in rows), rows
assert all(int(b[0]) > int(a[0]) for a,b in zip(rows,rows[1:])), rows
assert not re.search(r'overrun=[1-9]|timing: first=',s), rows
assert 'Guru Meditation' not in s and 'abort()' not in s
print('PASS ESP32-S3 QEMU boot, offline disabled, last cycle',rows[-1][0])
PY
