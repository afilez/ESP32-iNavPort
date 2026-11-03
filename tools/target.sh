#!/usr/bin/env bash
#
# target.sh - build one TARGET, iNav style.
#
# iNav builds a single board with `make <TARGET>` and reserves the full matrix
# for CI/release.  This script gives the TARGET_INSTANCE choice the same shape:
# `build <TARGET>` is the normal operation, `build-all` exists only for the
# release gate.
#
# Usage:
#   tools/target.sh list
#   tools/target.sh build FC_C6_GY87
#   tools/target.sh build-all
#   tools/target.sh test
#   tools/target.sh clean FC_C6_GY87
#
# A build tree lives in build-targets/<TARGET>/ and its sdkconfig in
# sdkconfig.<target-lowercase>.  When that file is missing it is derived from
# sdkconfig by replacing the TARGET_INSTANCE choice, so no TARGET is ever
# selected implicitly.
#
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD_ROOT=${BUILD_ROOT:-$ROOT/build-targets}
KCONFIG=$ROOT/main/Kconfig.projbuild

die() {
    printf 'target: %s\n' "$*" >&2
    exit 1
}

load_idf() {
    command -v idf.py > /dev/null 2>&1 && return 0
    local candidate=${IDF_PATH:-$HOME/esp/esp-idf}
    [ -f "$candidate/export.sh" ] || die "idf.py not found and no ESP-IDF at $candidate"
    # shellcheck disable=SC1091
    . "$candidate/export.sh" > /dev/null 2>&1
    command -v idf.py > /dev/null 2>&1
}

target_names() {
    grep -oE '^[[:space:]]*config TARGET_[A-Z0-9_]+' "$KCONFIG" \
        | awk '{print $2}' \
        | sed 's/^TARGET_//' \
        | grep -v '^NONE$'
}

require_target() {
    local target=${1:-}
    [ -n "$target" ] || die "missing TARGET (run: tools/target.sh list)"
    target_names | grep -qx "$target" || die "unknown TARGET: $target"
}

sdkconfig_for() {
    local target=$1
    local lower
    lower=$(printf '%s' "$target" | tr '[:upper:]' '[:lower:]')

    if [ "$target" = "FC_C6_GY87" ] && [ -f "$ROOT/sdkconfig.fc_c6_gy87" ]; then
        printf '%s\n' "$ROOT/sdkconfig.fc_c6_gy87"
        return 0
    fi
    if [ "$target" = "BRG_C6_LP_MSP_IBUS2_PWM" ] && [ -f "$ROOT/sdkconfig.brg_c6_lp_msp_ibus2_pwm" ]; then
        printf '%s\n' "$ROOT/sdkconfig.brg_c6_lp_msp_ibus2_pwm"
        return 0
    fi

    local out=$ROOT/sdkconfig.$lower
    if [ ! -f "$out" ]; then
        [ -f "$ROOT/sdkconfig" ] || die "no sdkconfig to derive $out from"
        printf 'deriving %s from sdkconfig (choice -> %s)\n' "$(basename "$out")" "$target" >&2
        python3 - "$ROOT/sdkconfig" "$out" "$target" <<'PY'
import re, sys
src, dst, target = sys.argv[1], sys.argv[2], sys.argv[3]
lines = open(src).read().splitlines()
keep = [l for l in lines
        if not re.match(r'^(CONFIG_TARGET_[A-Za-z0-9_]+=y|# CONFIG_TARGET_.* is not set)$', l)]
keep.append(f'CONFIG_TARGET_{target}=y')
open(dst, 'w').write('\n'.join(keep) + '\n')
PY
    fi
    printf '%s\n' "$out"
}

cmd_list() {
    target_names
}

cmd_build() {
    local target=${1:-}
    require_target "$target"
    load_idf
    local sdkconfig
    sdkconfig=$(sdkconfig_for "$target")
    mkdir -p "$BUILD_ROOT"
    printf 'building %s -> %s\n' "$target" "$BUILD_ROOT/$target"
    idf.py -B "$BUILD_ROOT/$target" -D SDKCONFIG="$sdkconfig" build
}

cmd_build_all() {
    local target
    for target in $(target_names); do
        cmd_build "$target"
    done
}

cmd_test() {
    cmake -S "$ROOT/test" -B "$ROOT/test/build"
    cmake --build "$ROOT/test/build" -j
    (cd "$ROOT/test/build" && ctest --output-on-failure)
}

cmd_clean() {
    local target=${1:-}
    require_target "$target"
    rm -rf -- "${BUILD_ROOT:?}/$target"
    printf 'removed %s\n' "$BUILD_ROOT/$target"
}

usage() {
    cat <<'EOF'
usage: tools/target.sh <command> [args]

  list                 list the TARGET instances in main/Kconfig.projbuild
  build <TARGET>       build one TARGET (the normal operation)
  build-all            build every TARGET (release gate only)
  test                 build and run the host test suite
  clean <TARGET>       remove one build tree
EOF
}

case "${1:-}" in
    list)      cmd_list ;;
    build)     shift; cmd_build "$@" ;;
    build-all) cmd_build_all ;;
    test)      cmd_test ;;
    clean)     shift; cmd_clean "$@" ;;
    *)         usage; exit 1 ;;
esac
