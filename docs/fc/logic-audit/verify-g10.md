# Counterexample verification — g10

### servo
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `servo 16 1100 1900 1500 50`. iNav treats index 16 as valid because `MAX_SUPPORTED_SERVOS` is 18, so it writes `servoParamsMutable(16)->min/max/middle/rate` and emits no bytes. The project rejects index 16 because `MAX_SUPPORTED_SERVOS` is 16, emits `### ERROR: servo expects <index 0..15> <min> <max> <middle> <rate -125..125>\r\n`, and leaves `servoParams[16]` untouched. Storage state and reply bytes both differ. A second input, `servo reset`, makes iNav print `Parse error` (the `r` is not a digit or `-`) with no write, while the project calls `servoParamsReset()` with no error output and rewrites all 16 slots. Empty input also differs in length: iNav prints 18 `servo ...` lines, the project prints 16.
- Evidence: iNav `src/main/flight/servos.h:23`, `src/main/fc/cli.c:1993`, `src/main/fc/cli.c:2027`, `src/main/fc/cli.c:2045`, `src/main/fc/cli.c:4854`; project `main/control/mixer.h:59`, `main/cli/console.c:1894`, `main/cli/console.c:1913`, `main/cli/console.c:1947`, `main/cli/console.c:290`.

### showdebug
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `showdebug` while iNav runs with `debugMode = DEBUG_RC_SMOOTHING` (set through the `debug_mode` setting in a build that exposes debug fields). iNav emits `Debug fields: [RC_SMOOTHING (n)]` followed by `DEBUG32_VALUE_COUNT` lines of the form `debug[i] = <value>`. The project has no `debugMode` or `debug[]` storage at all, so this command always emits exactly `Debug mode is disabled\r\n`. The reply byte stream differs and the project cannot reach the enabled branch. With iNav at its default `DEBUG_NONE` the two outputs coincide, so the difference is observable only in the enabled-debug state.
- Evidence: iNav `src/main/fc/cli.c:4881`, `src/main/fc/cli.c:4613`, `src/main/fc/cli.c:4618`; project `main/cli/console.c:316`, `main/cli/console.c:2516`, `main/cli/console.c:2520`.

### status
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `status`. iNav emits the firmware/target/version line, `GCC-...`, `System Uptime: N seconds`, `Current Time: ...`, `Voltage: 12.34V (3S battery - OK)`, `CPU Clock=160MHz` plus detected sensor names, optional ESC/SD/ADC blocks, and `System load: <percent>, cycle time: <int>, PID rate: <int>, RX rate: <int>, System rate: <int>`, then `Arming disabled flags:` followed by flag names taken from `armingFlags`. The project emits the version header and GCC line, `System Uptime`, then one literal `System load: n/a, cycle time: <n|n/a>, PID rate: <hz|n/a>, RX rate: <hz|n/a>, System rate: <hz|n/a>` line and `Arming disabled flags:\r\n` with no flag names, no voltage, no RTC time, no CPU clock, no sensor or ADC data. Reply bytes differ, and with a non-zero `armingFlags` iNav appends at least one flag name while the project appends nothing.
- Evidence: iNav `src/main/fc/cli.c:4882`, `src/main/fc/cli.c:3858`, `src/main/fc/cli.c:3875`, `src/main/fc/cli.c:4021`, `src/main/fc/cli.c:4028`; project `main/cli/console.c:318`, `main/cli/console.c:430`, `main/cli/console.c:461`, `main/cli/console.c:464`.

### temp_sensor
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `temp_sensor reset`. iNav calls `resetTempSensorConfig()`, restores every temperature-sensor field to defaults, writes to the PG block, and emits no bytes. The project routes the command to `cmdStub`, emits `### ERROR: unavailable\r\n`, and changes no stored state (there is no temperature-sensor config block in `main/`). Empty input also differs: iNav prints one `temp_sensor ...` line per configured sensor slot, the project prints the unavailable error.
- Evidence: iNav `src/main/fc/cli.c:4886`, `src/main/fc/cli.c:1350`, `src/main/fc/cli.c:1352`; project `main/cli/console.c:323`, `main/cli/console.c:649`, `main/cli/console.c:653`.

### timer_output_mode
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `timer_output_mode 0 MOTORS`. iNav validates timer 0 against `HARDWARE_TIMER_DEFINITION_COUNT`, sets `timerOverridesMutable(0)->outputMode = OUTPUT_MODE_MOTORS`, and prints the resulting `timer_output_mode 0 MOTORS` line. The project routes the command to `cmdStub`, emits `### ERROR: unavailable\r\n`, and stores no timer override. The stored state and reply bytes differ. Input `timer_output_mode` (no arguments) likewise prints all timer lines in iNav and the unavailable error in the project.
- Evidence: iNav `src/main/fc/cli.c:4900`, `src/main/fc/cli.c:3016`, `src/main/fc/cli.c:3019`, `src/main/fc/cli.c:3020`; project `main/cli/console.c:329`, `main/cli/console.c:649`, `main/cli/console.c:653`.

### wp
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `wp` with an empty waypoint list. iNav emits `#wp 0 valid` and then `NAV_MAX_WAYPOINTS` lines of `wp <i> <action> <lat> <lon> <alt> <p1> <p2> <p3> <flag>`. The project emits `#wp 0\r\n` (no `valid`/`invalid` suffix) followed by `Waypoint detail listing requires a waypoint getter\r\n`, and prints no per-slot lines. Input `wp reset` adds a second difference: iNav clears the list through `resetWaypointList()` and emits no bytes, while the project ignores the token, prints the count line plus the getter note, and returns true without clearing anything.
- Evidence: iNav `src/main/fc/cli.c:4891`, `src/main/fc/cli.c:1595`, `src/main/fc/cli.c:1605`, `src/main/fc/cli.c:1645`, `src/main/fc/cli.c:1650`; project `main/cli/console.c:325`, `main/cli/console.c:613`, `main/cli/console.c:617`, `main/cli/console.c:624`.
