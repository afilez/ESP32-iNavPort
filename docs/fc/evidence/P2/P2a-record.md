# P2 / P2a

Input revision: `docs/fc/components/p2-console-router.md` (rewritten contract, read 2026-10-22)

Produced:
- `main/cli/console.c` (iNav-compatible router, line editor, 58-command table, `help`/`version`/`status`/`exit`, stubs)
- `main/cli/console.h` (`consoleMode_t`, `consoleMode()`, `consolePromptPending()`; kept the four normative functions and `consoleErrorCount()`)
- `test/spec/test_console.c` (26 Unity tests: T1-T8, T20-T29, full stub sweep)
- `test/spec/fc_console_stub.c` / `.h` (fake `platformMillis()`, capture clear, clock set/advance)
- `test/CMakeLists.txt` (`P2_TARGET_NAME="TEST"` for the `test_console` target only)

Build: `cmake -S test -B test/build && cmake --build test/build -j` -> exit 0
Tests: `cd test/build && ctest --output-on-failure` -> 11/11 passed, 0 failed

```text
100% tests passed, 0 tests failed out of 11
```

`test_console`: 26 Tests 0 Failures 0 Ignored (OK)

Command count (P2a): 58 registered names, exactly Appendix A order
- 4 implemented: `help`, `version`, `status`, `exit`
- 48 permanent stubs
- 6 deferred names temporarily stubbed: `get`, `set`, `dump`, `diff`, `defaults`, `save`
- not registered: `board_name`, `board_align`, `boot`, `flash`, `mixer`

Deviations:
- `s_cliPending` is a separate boolean because §4.1 requires the pending flag to
  survive a `CONSOLE_MODE_MSP` frame; the mode alone cannot represent both.
- `s_promptRedraw` is a one-byte internal flag used for the ambiguous tab
  completion branch so the prompt is emitted before the redrawn typed prefix.
  It is not in the §6 budget table; externally the byte order matches the
  contract.
- `exit`/Ctrl-D set `s_resetRequested` and leave the console in `IDLE`; no
  platform reset API is called (§4.5 open question 1).
- `consoleInit()` does not call `halConsoleInit()` (unchanged from the previous
  console); HAL bring-up stays with board init.
- The `help` golden in `test_console.c` is a test-side copy of Appendix A/B so
  the assertion does not read the implementation table.

Contract rows from §11 applied: entry byte + 100 ms guard, banner, `\r\n# `
prompt, echoed input, `\010 \010` backspace, Ctrl-D/Ctrl-L, comment and trailing
space stripping, case-insensitive full-name dispatch, 63-data-byte cap with no
overflow error, 64-entry table, new exit/unknown/version/status strings.

MSP regression: `$M` and `$X` requests still produce the unchanged v1 reply and
return to `IDLE`; CLI mode disables MSP until `exit`/Ctrl-D.

Next: P2b (parameter commands) — blocked on C1; `save` also blocked on C2.

Open questions:
- HIL check of the iNav Configurator CLI tab on the shared console is pending
  hardware.
- Platform reset ownership for `exit`/`save`/`defaults` remains with H3/platform.
