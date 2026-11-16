# P1 / msp-save (2026-10-23)

Input: `MSP_EEPROM_WRITE` (250) persistence request for the iNav Configurator.
Produced:
- `main/protocol/msp/msp_fc.c`
- `main/protocol/msp/msp_fc.h`
- `main/fc_main.c`
- `test/spec/test_msp_fc.c`
- `docs/fc/evidence/P1/msp-save.md`

No other MSP command, config, CLI, CMake or test file changed. No IDF build
was run in this copy; no git operations were performed.

## Interface

| Hook | Signature | Weak default |
|---|---|---|
| Save | `bool mspFcSaveConfig(void)` | returns `true` (safe no-op) |

`main/fc_main.c` provides the strong FC implementation:

```c
bool mspFcSaveConfig(void)
{
    return storageSave();
}
```

Success/failure is reported through the hook return value, which the handler
returns to the transport.

## Handler behaviour

- Command id 250, payload size 0. `payloadSize(250)` returns 0.
- `mspFcHandle` leaves `*replyLen = 0` and calls `mspFcSaveConfig()` exactly
  once per request, then returns its result.
- `request->payload` and `request->dataSize` are never read; a request that
  carries extra bytes is ignored, not parsed.
- The handler never reboots. On success the transport emits the empty ACK and
  the Configurator may reboot afterwards; on failure `mspFcHandle` returns
  `false`, so `console.c` sends no frame and the client times out.
- Without a strong override (other targets and test binaries that link
  `msp_fc.c` alone) the weak default ACKs without writing. Verified with a
  standalone link that calls the handler with command 250:
  `ok=1 replyLen=0 reply0=0xAA` (reply buffer untouched).

Reference: iNav 7.1.0-RC1 `src/main/fc/fc_msp.c` `MSP_EEPROM_WRITE` ->
`writeEEPROM()`, reply carries no payload.

## Commands

```
cd /home/felix/Downloads/sensor_converter/.work/r14-msp-save
cmake -S test -B test/build                              -> exit 0
cmake --build test/build -j                              -> exit 0
ctest --test-dir test/build --output-on-failure
                                                         -> 51/51 passed, 0 failed
./test/build/test_msp_fc                                 -> 39 Unity tests, 0 failures
gcc -std=c11 -Wall -Wextra -Wpedantic -I main -I main/protocol/msp -I hw \
    -c main/protocol/msp/msp_fc.c                        -> exit 0
```

## Red / green

Before the handler existed, the three new cases failed for the expected
reason (command 250 was unknown):

```
test_eeprom_write_calls_hook_once:FAIL: Expected TRUE Was FALSE
test_eeprom_write_failure_returns_false:FAIL: Expected 1 Was 0
test_eeprom_write_ignores_payload:FAIL: Expected TRUE Was FALSE
39 Tests 3 Failures 0 Ignored
```

After the implementation:

```
39 Tests 0 Failures 0 Ignored
OK
```

## Tests

`test_msp_fc.c` grows from 36 to 39 Unity tests:

- `test_eeprom_write_calls_hook_once` — empty reply, reply length 0, reply
  buffer untouched, hook invoked exactly once.
- `test_eeprom_write_failure_returns_false` — a failing hook returns `false`
  with no crash, reply length 0, hook invoked exactly once.
- `test_eeprom_write_ignores_payload` — `dataSize = 4` with `0xFF` payload is
  ignored; hook invoked once, empty reply.

The test binary defines the strong hook and counts invocations; the other
binaries that link `msp_fc.c` (`test_console`, `test_port_config_*`) use the
weak default.

## Deviations

- The failure signal is the handler return value rather than a separate result
  hook; the transport already treats `false` as "send no reply".
- `replySize <= 0` still returns `false` before dispatch, as the existing
  contract requires, even though the reply payload is empty.

Next: component extension complete; Configurator save/reboot flow needs
hardware verification.
Open questions: none.
