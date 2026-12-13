#!/usr/bin/env bash
# One entry for developer builds, verification and private candidate bundles.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
export PYTHONDONTWRITEBYTECODE=1
unset PYTHONOPTIMIZE
usage() {
    echo 'usage: build.sh [--incremental] local|mobile|microros|hybrid [XPLAT [CACHE]]
       build.sh host | sil [OUT] | ros [OUT] | qualification OUT | package OUT' >&2
    exit 2
}
case "${1:-}" in
    host) exec bash scripts/check.sh "${XPLAT:?set XPLAT}" ;;
    sil) exec bash scripts/sil.sh "${2:-build/sil}" ;;
    ros) exec bash scripts/ros_check.sh "${2:-build/ros}" ;;
    qualification) exec python3 -B scripts/qualification.py "${2:?fresh external directory required}" ;;
    package) exec python3 -B scripts/package.py "${2:?new external directory required}" ;;
esac
flags=()
if [[ ${1:-} = --incremental ]]; then
    flags+=(--incremental)
    shift
fi
[[ ${1:-} =~ ^(local|mobile|microros|hybrid)$ ]] || usage
mode=$1
platform=${2:-${XPLAT:-}}
[[ -n $platform && $# -le 3 ]] || usage
if [[ $mode != local ]]; then
    flags+=(--cache "${3:-${CACHE:?set CACHE}}")
fi
export GIT_ALLOW_PROTOCOL='' IDF_COMPONENT_MANAGER=0 PIP_NO_INDEX=1
unset CFLAGS CXXFLAGS CPPFLAGS LDFLAGS CPATH C_INCLUDE_PATH CPLUS_INCLUDE_PATH
unset XPLAT_NATIVE_PYTHON CC CXX CMAKE_TOOLCHAIN_FILE SDKCONFIG SDKCONFIG_DEFAULTS
exec python3 -B scripts/firmware.py "${flags[@]}" "$mode" "$platform"
