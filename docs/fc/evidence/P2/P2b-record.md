# P2 / P2b

Input revision: `docs/fc/components/p2-console-router.md` (read 2026-10-22),
`docs/fc/evidence/P2/inav-cli-facts.md` (read 2026-10-22)

Produced:
- `main/cli/console.c` — real `get`, `set`, `dump`, `diff`, `defaults`, `save`
  replacing the P2a stubs; streaming `dump`/`diff` (at most 4 lines per
  `consoleProcess` call); C1 for parameter access, C2 for persistence.
- `main/fc_main.c` — `paramInit()`, `storageInit()`, `storageLoad()` before
  `consoleInit()`; return values ignored so a load failure keeps defaults and
  does not abort boot.
- `test/spec/test_console.c` — 22 new byte-exact P2b tests (48 total). The
  stub sweep now covers only the 48 permanent stubs.
- `test/CMakeLists.txt` — `test_console` links `main/config/param.c`,
  `main/config/param_defaults.c`, `main/config/storage.c` and
  `test/spec/mocks/fake_storage.c`; only this target changed.
- `test/spec/mocks/fake_storage.c` — `platformMillis()` guarded by
  `FAKE_STORAGE_EXTERNAL_MILLIS`; `test_console` defines it so the console
  stub remains the single clock. `test_storage` is unchanged.

Build (host): `cmake -S test -B test/build && cmake --build test/build -j`
-> exit 0

Tests (host): `cd test/build && ctest --output-on-failure`

```text
100% tests passed, 0 tests failed out of 13
```

`test_console`: `48 Tests 0 Failures 0 Ignored` (OK)

Build (IDF):

```text
$ . $IDF_PATH/export.sh && idf.py build
...
Project build complete.
sensor_converter.bin binary size 0x37500 bytes.
Smallest app partition is 0x100000 bytes.
IDF_BUILD_EXIT=0
```

Command coverage:
- `get <name>`, `get` (all), substring match, unknown name.
- `set <name>=<value>`, spaces around `=`, no `=`, no argument, `*`,
  out-of-range value, unknown name.
- `dump`, `dump showdefaults`, `dump all`; `diff`, `diff showdefaults`,
  `diff all`.
- `defaults`, `defaults noreboot`; `save` success and persistence failure.
- MSP v1/v2 routing, P2a editor/help/version/status/exit tests unchanged.

Deviations:
- The contract §3.4 describes `paramSet(name, text)`; the delivered C1 API is
  `paramSet(name, int32_t, int32_t *applied)`. P2 parses and range-checks the
  text against `paramAt()` before calling C1, so an out-of-range value still
  produces the documented `### ERROR: Invalid value.` line instead of C1's
  clamp. C1 was not modified.
- §5.7 only requires a silent `false` on a failed persist. The segment task
  requires an error line and an incremented console error counter; the
  implementation emits the existing iNav literal `### ERROR: unavailable\r\n`
  and increments `consoleErrorCount()`. No success text is printed.
- `fake_storage.c` gained a compile-time guard around `platformMillis()` so
  `test_console` can link both the console stub clock and the storage fake.
- `dump`/`diff` accept `master` and `showdefaults`; every other scope token
  (including `rates`) returns `### ERROR: unavailable\r\n` per §5.5. The facts
  file notes iNav itself falls back to a full dump for unknown tokens; the
  contract is authoritative here.
- The C1 `unit` field is not printed. iNav's value printer emits no unit and
  §5.3 defines only the value line plus the range line for numeric settings.

Next: P2 complete; HIL check of the iNav Configurator CLI tab remains open.

Open questions:
- None new. Platform reset ownership for `exit`/`save`/`defaults` remains with
  H3/platform (P2 prints the iNav text and returns to `IDLE`).
