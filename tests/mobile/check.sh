#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
out=$(mktemp -d)
trap 'rm -f -- "$out/contract"; rmdir "$out"' EXIT
gcc -std=c99 -Wall -Wextra -pedantic -Werror -O1 -g -pthread -DFB_LINUX \
    -fno-omit-frame-pointer -no-pie -fsanitize=address,undefined \
    -fno-sanitize-recover=all -Isimulation -Isrc/app -Iintegrations/mobile \
    -Icomponents/{control,motion,sensing,panel}/include \
    integrations/mobile/{codec,mobile}.c src/app/mailbox.c \
    components/control/{control,estimate}.c components/motion/motion.c \
    components/sensing/sensing.c simulation/plant.c tests/mobile/contract.c -lm -o "$out/contract"
"$out/contract"
