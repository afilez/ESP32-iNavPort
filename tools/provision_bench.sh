#!/usr/bin/env bash
# tools/provision_bench.sh — apply docs/fc/provisioning.md sections 1-3 over
# the FC_C6_GY87 console serial port, verify by readback, and save.
#
# - Idempotent by construction: every command re-asserts one fixed absolute
#   value, so re-running a completed pass changes nothing.
# - Never runs erase-flash/defaults and never writes anything not listed in
#   docs/fc/provisioning.md.
# - Calibration (doc section 4) and servo direction checks (doc section 6,
#   [BENCH]) are physical steps: this script prints the reminder and does not
#   pretend to perform them.
#
# Usage:
#   tools/provision_bench.sh [--port /dev/ttyACM0] [--dry-run]
#   tools/provision_bench.sh /dev/ttyACM1            # positional port
set -euo pipefail

PORT="/dev/ttyACM0"
DRY_RUN=0
BAUD=115200          # ignored by USB Serial/JTAG, set for CDC-ACM sanity
CMD_TIMEOUT=10       # seconds to wait for the "# " prompt after a command
BOOT_TIMEOUT=30      # seconds to wait for the console after the port-open reset

usage() {
    sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'
}

while [ $# -gt 0 ]; do
    case "$1" in
        --port)
            [ $# -ge 2 ] || { echo "error: --port needs an argument" >&2; exit 2; }
            PORT="$2"
            shift 2
            ;;
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        -*)
            echo "error: unknown option $1" >&2
            usage >&2
            exit 2
            ;;
        *)
            PORT="$1"
            shift
            ;;
    esac
done

# Provisioning sequence — the exact lines documented in
# docs/fc/provisioning.md sections 1-3 (serial bindings, smix rules,
# pwm range, servo travel, output feature).  Absolute values only.
COMMANDS=(
    # 1. Serial ports: row1 UART0 RX_SERIAL(CRSF, mask 64), row2 UART1
    #    GPS(mask 2) gps-slot 9600, row3 LP UART MSP(mask 1) msp-slot 115200.
    "serial 1 64"
    "serial 2 2 0 9600"
    "serial 3 1 115200"
    # 2. Mixer rules: sources 0=ROLL 1=PITCH 2=YAW 3=THROTTLE, rate 100
    #    full deflection, speed 0, condition omitted -> -1 (always true).
    "smix 0 0 0 100 0"
    "smix 1 1 0 -100 0"
    "smix 2 2 3 100 0"
    "smix 3 3 1 100 0"
    "smix 4 4 2 100 0"
    # 3. PWM pulse range and per-servo travel (factory values asserted).
    "set pwm_min_us=1000"
    "set pwm_max_us=2000"
    "servo 0 1000 2000 1500 100"
    "servo 1 1000 2000 1500 100"
    "servo 2 1000 2000 1500 100"
    "servo 3 1000 2000 1500 100"
    "servo 4 1000 2000 1500 100"
    "feature +PWM_OUTPUT_ENABLE"
)

# Readback asserts (doc section 6): list commands whose replies must contain
# a signature line proving the write above took effect.  Format:
#   "<command>|<required substring>"
READBACKS=(
    "smix|smix 0 0 0 100 0 -1"
    "smix|smix 1 1 0 -100 0 -1"
    "smix|smix 2 2 3 100 0 -1"
    "smix|smix 3 3 1 100 0 -1"
    "smix|smix 4 4 2 100 0 -1"
    "servo|servo 0 1000 2000 1500 100"
    "servo|servo 4 1000 2000 1500 100"
    "serial|0x40"
    "mixer|ROLL"
)

if [ "$DRY_RUN" -eq 1 ]; then
    echo "# dry run: would send to ${PORT} (never sends, never erases)"
    for cmd in "${COMMANDS[@]}"; do
        echo "$cmd"
    done
    echo "save"
    echo "# reminder: calib gyro/accel/mag and the [BENCH] direction check"
    echo "# (docs/fc/provisioning.md sections 4 and 6) stay manual."
    exit 0
fi

[ -w "$PORT" ] || { echo "error: console port $PORT not writable" >&2; exit 1; }

stty -F "$PORT" "$BAUD" raw -echo -echoe -echok min 0 time 1

# One open for the whole session: opening toggles DTR/RTS and resets the
# chip (tools/tcp_serial_bridge.py docstring), so never reopen per command.
exec 3<>"$PORT"

cleanup() {
    exec 3<&- 3>&- || true
}
trap cleanup EXIT

BUF=""

# read_until_prompt <timeout-seconds>: consume bytes until the CLI prompt
# "# " is seen or the deadline passes.  Returns 0 on prompt, 1 on timeout.
read_until_prompt() {
    local deadline=$((SECONDS + $1))
    local ch
    BUF=""
    while [ "$SECONDS" -lt "$deadline" ]; do
        if IFS= read -r -t 1 -n 1 ch <&3; then
            BUF+="$ch"
            case "$BUF" in
                *'# ') return 0 ;;
            esac
        fi
    done
    return 1
}

fail_on_error() {
    if printf '%s' "$BUF" | grep -q '### ERROR'; then
        echo "error: CLI rejected '$1'" >&2
        printf '%s\n' "$BUF" | tr -d '\r' | sed 's/^/  fc: /' >&2
        exit 1
    fi
}

send_cmd() {
    printf '%s\r\n' "$1" >&3
    if ! read_until_prompt "$CMD_TIMEOUT"; then
        echo "error: timeout waiting for prompt after '$1'" >&2
        exit 1
    fi
    fail_on_error "$1"
}

# Wake the console: the board may still be booting after the open-reset, and
# the port opens in MSP mode.  '#' switches it to the CLI (console.c: a '#'
# byte in CONSOLE_MODE_IDLE sets CONSOLE_MODE_CLI_PENDING); a bare newline does
# nothing, so every wake attempt sends the CLI entry sequence.
boot_deadline=$((SECONDS + BOOT_TIMEOUT))
while ! read_until_prompt 2; do
    printf '#\r\n' >&3
    if [ "$SECONDS" -ge "$boot_deadline" ]; then
        echo "error: no CLI prompt on $PORT within ${BOOT_TIMEOUT}s" >&2
        exit 1
    fi
done

echo "provisioning $PORT (sequence from docs/fc/provisioning.md)"
for cmd in "${COMMANDS[@]}"; do
    send_cmd "$cmd"
    echo "  ok: $cmd"
done

for spec in "${READBACKS[@]}"; do
    cmd=${spec%%|*}
    sig=${spec#*|}
    send_cmd "$cmd"
    if ! printf '%s' "$BUF" | grep -qF -- "$sig"; then
        echo "error: readback of '$cmd' missing signature '$sig'" >&2
        printf '%s\n' "$BUF" | tr -d '\r' | sed 's/^/  fc: /' >&2
        exit 1
    fi
    echo "  readback ok: $sig"
done

echo "reminder [BENCH]: run docs/fc/provisioning.md section 4 (calib" \
     "gyro/accel/mag, board alignment) and the section 6 direction check;" \
     "they need physical observation and are not automated here."

# Final save persists and reboots (console.c cmdSave); the USB device drops,
# so do not wait for a prompt afterwards.  Re-running this script after the
# reboot reads the persisted values back — that run is the persistence proof.
printf 'save\r\n' >&3
echo "sent 'save' (board reboots); re-run this script after reboot to verify persistence"
