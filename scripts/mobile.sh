#!/usr/bin/env bash
# Build the Linux service separately from the ESP-IDF Python environment.
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
unset PYTHONOPTIMIZE
out=build/mobile-host
python=${FISHBOT_HTTP_PYTHON:-/usr/bin/python3}
mkdir -p "$out"
"$python" -B integrations/ros/fields.py "$out/fb_feedback_fields.h"
gcc -std=c99 -O2 -Wall -Wextra -Werror -pedantic -DFB_LINUX \
    -fPIC -shared -Wl,-z,defs -pthread \
    -Icomponents/{motion,control,sensing,panel}/include -Isrc/app \
    -Iintegrations/{mobile,ros} -Isimulation -I"$out" \
    integrations/mobile/{codec,mobile,host}.c integrations/ros/external.c \
    src/app/mailbox.c simulation/plant.c components/motion/motion.c \
    components/control/{control,estimate}.c components/sensing/sensing.c \
    -lm -o "$out/libfishbot.so.$$"
mv "$out/libfishbot.so.$$" "$out/libfishbot.so"
if [[ ${1:-} == --compile ]]; then exit 0; fi
lock=dependencies/mobile-host.lock
deps="$out/py-$("$python" -c 'import sys;print(sys.implementation.cache_tag)')-$(sha256sum "$lock" | cut -c1-16)"
if [[ ! -e "$deps/.complete" ]]; then
    staging=$(mktemp -d "$out/pip.XXXXXX")
    "$python" -m pip install --disable-pip-version-check --only-binary=:all: \
        --require-hashes --no-deps --target "$staging" -r "$lock"
    touch "$staging/.complete"
    mv -T "$staging" "$deps"
fi
export PYTHONPATH="$PWD/$deps:$PWD${PYTHONPATH:+:$PYTHONPATH}"
if [[ ${1:-} == --browser ]]; then
    exec "$python" -B tests/mobile/browser.py "${2:?provide an output directory}"
fi
if [[ ${1:-} == --test-ros ]]; then
    shift
    exec "$python" -B tests/ros2/mobile_test.py "$@"
fi
if [[ ${1:-} == --test ]]; then
    shift
    if [[ " $* " != *" --only-stability "* ]]; then
        "$python" -B tests/mobile/reservation.py
    fi
    exec "$python" -B tests/mobile/integration.py "$@"
fi
if [[ " $* " != *" --headless "* ]]; then
    (cd clients/web && { [[ -d node_modules ]] || npm ci; } && npm run build)
fi
exec "$python" -B integrations/mobile/server.py "$@"
