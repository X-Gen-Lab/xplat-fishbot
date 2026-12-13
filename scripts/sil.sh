#!/usr/bin/env bash
# Independent CPU-only build of the production graph and deterministic runner.
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
unset PYTHONOPTIMIZE
out=${1:-build/sil}
[[ ! -e "$out" ]] || { echo "Expected a new SIL directory: $out" >&2; exit 1; }
mkdir -p "$out"
python3 -B scripts/check_reference.py
python3 -B simulation/run.py "$out"
python3 -B tests/low_speed.py "$out"
echo "PASS sil-report.json $(sha256sum < "$out/report.json" | cut -d' ' -f1)"
