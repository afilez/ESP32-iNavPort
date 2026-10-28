#!/usr/bin/env bash
set -uo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
FAIL=0

# Strip C comments first: source comments name the prohibition itself, so a raw grep false-positives.
strip_comments() {
    perl -0777 -pe 's{/\*.*?\*/}{ my $m = $&; $m =~ s/[^\n]//g; $m }gse; s{//[^\n]*}{}g' "$1"
}

for dir in main/math main/attitude main/control main/nav main/sensors; do
    [ -d "$dir" ] || continue
    HITS=0
    while IFS= read -r -d '' file; do
        # batteryProfile_t.motor mirrors iNav's float throttleIdle/throttleScale
        # verbatim; it is a storage copy with no arithmetic here, and the single
        # conversion to Q16 lives in main/fc/input_table.c.
        case "$file" in
            main/sensors/battery.h) continue ;;
        esac
        if strip_comments "$file" | grep -nE '\b(float|double)\b'; then
            echo "FAIL: float/double in $dir"
            HITS=1
        fi
    done < <(find "$dir" -type f \( -name '*.c' -o -name '*.h' \) -print0)
    [ "$HITS" -eq 0 ] || FAIL=1
done

BUILD=${HOST_BUILD:-test/build}
if [ ! -d "$BUILD" ]; then
    echo "FAIL: host build directory $BUILD is missing"
    FAIL=1
else
    for obj in $(find "$BUILD" -name '*.o' 2>/dev/null | grep -E 'math/fixed\.c\.o$|libfixmath/fix16(_sqrt)?\.c\.o$'); do
        if nm -u "$obj" | grep -qE '__(add|sub|mul|div)sf3|__extendsf|__truncdf|sqrtf|powf|sinf|cosf|fmod|floor|ceil'; then
            echo "FAIL: soft-float or libm reference in $obj"
            nm -u "$obj" | grep -E '__(add|sub|mul|div)sf3|__extendsf|__truncdf|sqrtf|powf|sinf|cosf|fmod|floor|ceil'
            FAIL=1
        fi
    done
fi

if grep -rnE '#include *[<"](driver/|freertos/|esp_)' main --include='*.c' --include='*.h' \
    | grep -v 'uart/uart_manager.c'; then
    echo "FAIL: platform include outside the documented exception"
    FAIL=1
fi

if grep -rnE '205887|411775|3373259426|3\.14159' main --include='*.c' --include='*.h' \
    | grep -v 'main/math/units.h'; then
    echo "FAIL: pi or 2*pi defined outside units.h"
    FAIL=1
fi

if [ "$FAIL" -eq 0 ]; then
    echo "check_fixed: OK"
fi
exit "$FAIL"
