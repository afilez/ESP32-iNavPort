# P2 / CLI `pid` and `wp`

Input revision: `main/cli/console.c` (read 2026-10-23),
`main/config/param_defaults.c`, `main/control/control.c`,
`main/nav/waypoint.h`, `docs/fc/evidence/P2/inav-cli-facts.md`.

Command scope: replace the `pid` and `wp` stubs with real output. Claimed
files only: `main/cli/console.c`, `test/spec/test_console.c`, this record.

## Produced

- `main/cli/console.c`
  - `cmdPid`: no argument prints the roll/pitch/yaw P/I/D table from
    `pid_<axis>_kp/ki/kd`; `pid <roll|pitch|yaw>` prints one row; any other
    axis prints `### ERROR: Invalid PID axis` and increments the console
    error count. Values are the raw Q16.16 integers, not floats.
  - `cmdWp`: prints the N4 waypoint count as `#wp <count>` plus a statement
    that the detail listing needs a waypoint getter.
  - Both entries now point at real handlers; the `pid` help string describes
    the delivered grammar.
- `test/spec/test_console.c` — four byte-exact tests (`pid` all axes,
  `pid yaw`, `pid aileron`, `wp` empty), updated `help` golden row, `pid`/`wp`
  removed from the stub sweep, and a `waypointCount` stub for this target.
- This record.

## Command transcripts

`pid`:

```text
# pid
axis        P      I      D
roll     3277   6554      0
pitch    3277   6554      0
yaw     19661   6554      0

#
```

`pid yaw`:

```text
# pid yaw
yaw     19661   6554      0

#
```

`pid aileron`:

```text
# pid aileron
### ERROR: Invalid PID axis

#
```

`wp` with an empty N4 list:

```text
# wp
#wp 0
Waypoint detail listing requires a waypoint getter

#
```

The `#` prompt line and CRLF placement are the existing console prompt. The
tests assert the complete byte stream, including the echoed command text.

## Build and tests (host, in the copy)

```text
$ cmake -S test -B test/build && cmake --build test/build -j
BUILD_EXIT=0

$ cd test/build && ctest --output-on-failure
100% tests passed, 0 tests failed out of 51
Total Test time (real) =   2.88 sec

$ ./test_console
64 Tests 0 Failures 0 Ignored
OK
```

TDD order: the four new tests were added first. `test_console` reported
`64 Tests 7 Failures` (three help-output golden tests whose expected byte
stream was updated for the new `pid` help row, plus the four new tests), then
`64 Tests 0 Failures` after the handlers were added. `console.c` also compiles
clean with `-Wall -Wextra -Werror` under the `test_console` include set.

No IDF build was run in the copy (task constraint); the FC build is verified
at merge.

## Limitations and deviations

- **Waypoint detail is not listed.** N4 exposes `waypointCount`,
  `waypointActiveIndex` and `waypointActive`, but no per-index getter, so each
  waypoint's north/east/alt cannot be read without new nav code. Per the task,
  `wp` prints the count and the getter requirement instead; no nav code was
  added.
- **Angle-loop gain today.** `control.c` loads `angle_kp` with a private
  fallback, but the C1 defaults table has no `angle_kp` entry. `pid` prints
  `angle_kp <raw>` only when `paramGet("angle_kp")` succeeds, so the line is
  absent on the current table. No parameter was added.
- **Host fixture omits the PID parameters.** `test_console` is compiled with
  `PARAM_DEFAULTS_NO_MIXER`, so `pid_<axis>_*` are absent from that target's
  C1 table. `cmdPid` falls back to the same Q16.16 values `control.c` uses when
  a `pid_*` name is missing (3277/6554/0, 3277/6554/0, 19661/6554/0). In the
  firmware the names are present, so the C1 values are printed unchanged.
- **Weak `waypointCount` reference.** `test_port_config_*` also compile
  `console.c` but do not link `nav/waypoint.c`, and their shared
  `test/CMakeLists.txt` is outside the claimed files. `console.c` therefore
  references `waypointCount` weakly and prints count 0 if the symbol is not
  linked; the firmware links the strong N4 definition. `test_console` provides
  a strong empty-list stub.
- **`pid` help text is not the iNav programming-framework literal.** The
  delivered command reports controller gains; the inherited literal described
  a different, unimplemented grammar. The help row and its golden test now
  document `[roll|pitch|yaw]`.
