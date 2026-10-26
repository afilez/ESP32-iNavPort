# P2 / 1

Input revision: `docs/fc/components/p2-console-router.md` (status: draft, read 2026-10-22)

Produced:
- `main/cli/console.c` (added `consoleInit` and the default `help`/`version`/`status` commands)
- `main/cli/console.h` (added `consoleErrorCount`)
- `test/spec/test_console.c` (13 Unity tests)
- `test/spec/fc_console_stub.c`
- `test/spec/fc_console_stub.h`
- `test/CMakeLists.txt` (added `../main/cli` include and `test_console` target + ctest entry)
- `main/CMakeLists.txt` (registered `cli/console.c` and `protocol/msp/msp_fc.c`)

Build: `cmake -S test -B test/build && cmake --build test/build -j` -> exit 0
Tests: `cd test/build && ctest --output-on-failure` -> 11/11 passed, 0 failed

```text
100% tests passed, 0 tests failed out of 11
```

`test_console`: 13 Tests 0 Failures 0 Ignored (OK)

Deviations:
- `consoleInit()` also clears the command table and the error counter, so a
  fresh or repeated init exposes exactly the default command set and `status`
  reports 0. Command registration still happens once at init.
- MSP parse aborts now increment the console error counter before returning to
  text mode (document §5); a test drives a bad-checksum frame and checks the
  counter plus text-mode recovery.
- `consoleInit()` does not call `halConsoleInit()`; the task defines init as
  parser/line reset plus default registration, and HAL bring-up stays with the
  board init. The stub still implements the full `hal_console.h` interface.
- `main/cli/console.c` includes `../protocol/msp/msp_fc.h` and
  `../protocol/msp/msp_protocol.h` (same style as `main/bridge/msp_to_crsf.c`)
  because the firmware component does not put `main/protocol/msp` on the
  include path.
- Extra coverage beyond §7: 96-byte boundary accepted, `status` after one
  counted failure, and MSP bad-checksum recovery. §7's HIL row (CLI and
  Configurator on the same USB port) is not covered by a host test.

Next: component complete

Open questions:
- HIL verification of alternating CLI commands and Configurator polls is
  pending hardware.
- `msp_protocol.c` packs the v1 size into the command word (existing KNOWN
  ISSUE); `MSP_API_VERSION` has size 0 and is unaffected, and it is the only
  v1 command the test drives.
