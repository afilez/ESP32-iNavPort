#!/usr/bin/env bash
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"

LOG_DIR=$(mktemp -d)
NAMES=()
STATUS=()
CURRENT=""

summary() {
    code=$?
    rm -rf "$LOG_DIR"
    echo
    echo "== verify summary =="
    local i
    for i in ${NAMES[@]+"${!NAMES[@]}"}; do
        printf '%-4s %s\n' "${STATUS[$i]}" "${NAMES[$i]}"
    done
    if [ -n "$CURRENT" ] && [ "$code" -ne 0 ]; then
        printf '%-4s %s\n' "FAIL" "$CURRENT"
    fi
    if progress_line=$(bash "$ROOT/tools/progress.sh" --summary 2>&1); then
        echo "$progress_line"
    else
        echo "progress: unavailable ($progress_line)"
    fi
    if [ "$code" -eq 0 ]; then
        echo "verify: PASS"
    else
        echo "verify: FAIL (exit $code)"
    fi
    exit "$code"
}
trap summary EXIT

step() {
    CURRENT="$1"
    echo
    echo "== $1 =="
}

pass() {
    NAMES+=("$CURRENT")
    STATUS+=("PASS")
    CURRENT=""
}

run_logged() {
    local log="$1"
    shift
    if ! "$@" > "$log" 2>&1; then
        tail -n 40 "$log" >&2
        return 1
    fi
}

load_idf() {
    if command -v idf.py > /dev/null 2>&1; then
        return 0
    fi
    local candidate=${IDF_PATH:-$ROOT/tools/reference/esp-idf}
    if [ ! -f "$candidate/export.sh" ]; then
        echo "idf.py not found and no ESP-IDF at $candidate" >&2
        return 1
    fi
    # shellcheck disable=SC1091
    . "$candidate/export.sh" > /dev/null 2>&1
    command -v idf.py > /dev/null 2>&1
}

step "host ctest"
run_logged "$LOG_DIR/host-build.log" cmake -S test -B test/build
run_logged "$LOG_DIR/host-build.log" cmake --build test/build -j
(cd test/build && ctest --output-on-failure)
pass

step "check_fixed"
bash tools/check_fixed.sh
pass

step "check_plan"
bash tools/check_plan.sh
pass

step "IDF build (FC_C6_GY87)"
load_idf
run_logged "$LOG_DIR/idf-fc.log" idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 build
pass

step "IDF build (default)"
run_logged "$LOG_DIR/idf-default.log" idf.py build
pass

step "IDF build (FC_C6_NOGYRO)"
run_logged "$LOG_DIR/idf-fc-nogyro.log" \
    idf.py -B build-targets/FC_C6_NOGYRO \
    -D SDKCONFIG=sdkconfig.fc_c6_nogyro \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.fc_c6_nogyro" \
    build
pass

CURRENT=""
