#!/usr/bin/env bash
# Build and run the T3 software-in-the-loop scenarios.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$ROOT/test/build"
RUNNER="$BUILD/sil_runner"
SELF_TEST="$BUILD/sil_self_test"
REPORTS="$ROOT/test/sil/reports"

mkdir -p "$REPORTS"

cmake -S "$ROOT/test" -B "$BUILD" >/dev/null
cmake --build "$BUILD" -j >/dev/null

"$SELF_TEST" | tee "$REPORTS/self_test.txt"
echo

failed=0
scenarios="$("$RUNNER" --list)"
while IFS= read -r scenario; do
    [ -n "$scenario" ] || continue
    if "$RUNNER" "$scenario" | tee "$REPORTS/$scenario.txt"; then
        echo
    else
        failed=$((failed + 1))
        echo
    fi
done <<< "$scenarios"

if [ "$failed" -ne 0 ]; then
    echo "SIL: $failed scenario(s) did not match the expected result"
    exit 1
fi
echo "SIL: all scenarios matched the expected result"
