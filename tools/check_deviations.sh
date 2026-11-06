#!/usr/bin/env bash
# Deviation register gate. Read-only.
# Usage: tools/check_deviations.sh [REGISTER]
# Exit 0 when every P-item has a row with a valid status and any non-none
# deviation carries an equivalence test; 1 on any gap.

set -u

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT" || exit 2

REGISTER=${1:-docs/fc/port-deviations.md}
TABLE=${2:-}
GROUP_LIST="fw nav_fw nav_fw_land nav_land nav_emerg nav_auto_disarm nav_fw_launch"

gaps=0
gap() {
    printf 'GAP %-10s %s\n' "$1" "$2"
    gaps=$((gaps + 1))
}

if [ ! -f "$REGISTER" ]; then
    gap REGISTER "$REGISTER is missing"
    printf 'deviations: %d gap(s)\n' "$gaps"
    exit 1
fi
if [ ! -s "$REGISTER" ]; then
    gap REGISTER "$REGISTER is empty"
    printf 'deviations: %d gap(s)\n' "$gaps"
    exit 1
fi

parsed=$(awk -F'|' '
function trim(s) {
    gsub(/^[ \t]+/, "", s)
    gsub(/[ \t]+$/, "", s)
    return s
}
function cells(line,    last, i, n, f) {
    for (i = 1; i <= 6; i++) cell[i] = ""
    last = split(line, f, /\|/)
    if (f[last] ~ /^[ \t]*$/) last--
    n = last - 1
    for (i = 1; i <= n; i++) cell[i] = trim(f[i + 1])
    return n
}
function emit_gap(cls, detail) {
    printf "GAP%c%s%c%s\n", S, cls, S, detail
}
BEGIN { S = sprintf("%c", 31); header = 0 }
/^\|[ \t]*Item[ \t]*\|/ {
    header = 1
    n = cells($0)
    if (n != 6) {
        emit_gap("HEADER", n " column(s), expected 6")
    } else {
        expect[1] = "Item"; expect[2] = "Deviation"
        expect[3] = "Hardware reason"; expect[4] = "Equivalence test"
        expect[5] = "Settings groups"; expect[6] = "Status"
        for (i = 1; i <= 6; i++)
            if (cell[i] != expect[i])
                emit_gap("HEADER", "column " i " is \"" cell[i] "\", expected \"" expect[i] "\"")
    }
    next
}
/^\|[ \t]*P[0-9]+[ \t]*\|/ {
    n = cells($0)
    item = cell[1]
    dev = cell[2]
    test_cell = cell[4]
    groups_cell = cell[5]
    status = cell[6]
    if (n != 6)
        emit_gap("COLUMNS", item " has " n " column(s), expected 6")
    if (dev == "")
        emit_gap("DEVIATION", item " has an empty deviation")
    if (status != "pending" && status != "implemented")
        emit_gap("STATUS", item " has invalid status \"" status "\"")
    if (dev != "" && dev != "none" && (test_cell == "" || test_cell == "-"))
        emit_gap("TEST", item " deviation \"" dev "\" has no equivalence test")
    printf "ROW%c%s%c%s%c%s%c%s%c%s\n", S, item, S, dev, S, test_cell, S, groups_cell, S, status
    next
}
END {
    if (!header)
        emit_gap("HEADER", "missing | Item | ... | header row")
}
' "$REGISTER")

items=()
devs=()
tests=()
grps=()
stats=()

while IFS=$'\x1f' read -r kind a b c d e; do
    [ -n "$kind" ] || continue
    case "$kind" in
        GAP) gap "$a" "$b" ;;
        ROW)
            items+=("$a")
            devs+=("$b")
            tests+=("$c")
            grps+=("$d")
            stats+=("$e")
            ;;
    esac
done <<< "$parsed"

if [ "${#items[@]}" -eq 0 ]; then
    gap REGISTER "$REGISTER has no P-item rows"
else
    for i in 1 2 3 4 5 6 7 8 9 10 11 12; do
        item="P$i"
        count=0
        for j in "${!items[@]}"; do
            [ "${items[$j]}" = "$item" ] && count=$((count + 1))
        done
        if [ "$count" -eq 0 ]; then
            gap ITEM "$item is missing"
        elif [ "$count" -gt 1 ]; then
            gap ITEM "$item appears $count times"
        fi
    done

    for j in "${!items[@]}"; do
        case "${items[$j]}" in
            P1|P2|P3|P4|P5|P6|P7|P8|P9|P10|P11|P12) ;;
            *) gap ITEM "${items[$j]} is not a plan item" ;;
        esac
    done

    for group in $GROUP_LIST; do
        contributors=0
        all_implemented=1
        for j in "${!items[@]}"; do
            listed=0
            rest="${grps[$j]},"
            while [ -n "$rest" ]; do
                token=${rest%%,*}
                rest=${rest#*,}
                token=$(printf '%s' "$token" | tr -d ' ')
                [ "$token" = "$group" ] && listed=1
            done
            if [ "$listed" -eq 1 ]; then
                contributors=$((contributors + 1))
                [ "${stats[$j]}" = "implemented" ] || all_implemented=0
            fi
        done
        [ "$contributors" -eq 0 ] && continue
        [ "$all_implemented" -eq 1 ] || continue
        table_arg=()
        [ -n "$TABLE" ] && table_arg=(--table "$TABLE")
        if ! out=$(python3 tools/param_inav_index_check.py ${table_arg[@]+"${table_arg[@]}"} --group "$group" 2>&1); then
            gap GROUP "$group settings incomplete: $(printf '%s\n' "$out" | tail -n 1)"
        fi
    done
fi

if [ "$gaps" -eq 0 ]; then
    echo "deviations: OK"
    exit 0
fi
printf 'deviations: %d gap(s)\n' "$gaps"
exit 1
