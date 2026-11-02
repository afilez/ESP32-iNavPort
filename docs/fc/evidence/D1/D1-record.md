# D1 / dump-restore round trip (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

CLI is entered with a leading `#`.

1. `dump` -> capture the body.
2. `defaults` (reboots).
3. Replay the captured dump body line by line at ~28 ms spacing.
4. `save`.
5. `dump` again.

## Output

First `dump`: 275 non-empty lines.
Second `dump`: 275 lines.
`difflib` comparison of the two dumps: no difference (`IDENTICAL`).

## Verdict

(b) met: `dump` -> `defaults` -> restore -> `save` -> `dump` is byte-identical.

## Correction 2026-11-02 (console reset fix)

The step-2 `defaults (reboots)` above did **not** actually reboot. `leaveCli()`
set `s_resetRequested = true`, but no code path read it, so `defaults`, `save`
and `MSP_EEPROM_WRITE` persisted (or reset RAM) and left the running state
stale. The original round trip therefore compared dumps while the board was
still running the pre-defaults RAM image; it did not prove a boot-time reload.

After adding the deferred reboot (`consoleResetRequested()` observed in the
housekeeping slot, 300 ms after the reply), the round trip was re-run on the
same board (`/dev/ttyACM1`, `RESET: software (3)`):

1. `dump` -> 291 non-empty lines.
2. `defaults` -> `Resetting to defaults\r\nRebooting`, followed by
   `rst:0xc (SW_CPU)` and a fresh boot; `status` after re-entering CLI showed
   `System Uptime: 2 seconds`.
3. Replayed the 291 lines at 35 ms spacing.
4. `save` -> `Saving\r\nRebooting`, followed by another `rst:0xc (SW_CPU)`.
5. `dump` -> 291 lines; `difflib` unified diff: `IDENTICAL`.

A first replay at 28 ms spacing lost four trailing `set` lines (dump2 differed
in `serialrx_provider`, `applied_defaults`, `mag_hardware`,
`servo_pwm_rate`); 35 ms spacing replayed cleanly. The original D1 verdict
"byte-identical" is now valid for a real reboot-reload cycle, not only for an
in-RAM replay.
