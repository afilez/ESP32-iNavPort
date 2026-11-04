### assert
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input `assert` with no assertion recorded. With `USE_ASSERT` compiled in, iNav replies `No assert() failed\r\n`; the project replies `### ERROR: unavailable\r\n`. After a failed assertion iNav replies `Assertion failed at line <n>\r\n` (plus `, file <path>` when known) and sets `commandBatchError`/increments `commandBatchErrorCount` while a batch is active; the project still replies `### ERROR: unavailable\r\n` and changes no batch state. If `USE_ASSERT` is not compiled in, iNav replies `### ERROR: Unknown command, try 'help'\r\n`, which also differs from the project reply.
- Evidence: iNav `src/main/fc/cli.c:706`, `src/main/fc/cli.c:4760`, `src/main/fc/cli.c:717`; project `main/cli/console.c:210`, `main/cli/console.c:649`, `main/cli/console.c:653`

### batch
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input `batch start`. With `USE_CLI_BATCH` compiled in, iNav replies `Command batch started\r\n`, sets `commandBatchActive=true`, clears `commandBatchError` and `commandBatchErrorCount`, and a later failing command makes `save` abort; the project replies `### ERROR: unavailable\r\n` and changes no state, so a later `save` proceeds. With the guard absent, iNav replies `### ERROR: Unknown command, try 'help'\r\n`, still differing from the project reply.
- Evidence: iNav `src/main/fc/cli.c:3627`, `src/main/fc/cli.c:3630`, `src/main/fc/cli.c:4764`, `src/main/fc/cli.c:3654`; project `main/cli/console.c:215`, `main/cli/console.c:653`

### beeper
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input `beeper list`. With `BEEPER` or `USE_DSHOT` compiled in, iNav replies `Available:` followed by table entry names and a newline; the project replies `### ERROR: unavailable\r\n`. Input `beeper -CHIRP` additionally changes iNav's persisted beeper-off mask through `beeperOffSet(mask)`, while the project changes no beeper state. With the guard absent, iNav replies `### ERROR: Unknown command, try 'help'\r\n`, still differing from the project reply.
- Evidence: iNav `src/main/fc/cli.c:3226`, `src/main/fc/cli.c:3249`, `src/main/fc/cli.c:3267`, `src/main/fc/cli.c:4767`; project `main/cli/console.c:216`, `main/cli/console.c:653`

### blackbox
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input `blackbox list`. With `USE_BLACKBOX` compiled in, iNav replies `Available: ` followed by names from `blackboxIncludeFlagNames[]` and a newline; the project replies `### ERROR: unavailable\r\n`. Input `blackbox -GPS` changes iNav's `blackboxConfig()->includeFlags` through `blackboxIncludeFlagClear(mask)` and echoes `Disabled GPS\r\n`; the project changes no include flags. With the guard absent, iNav replies `### ERROR: Unknown command, try 'help'\r\n`, still differing from the project reply.
- Evidence: iNav `src/main/fc/cli.c:3151`, `src/main/fc/cli.c:3174`, `src/main/fc/cli.c:4795`; project `main/cli/console.c:237`, `main/cli/console.c:653`

### cli_delay
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input `cli_delay 100`. iNav sets `cliDelayMs=100`, replies `CLI delay set to 100 ms\r\n`, then sleeps 100 ms after that newline and after every later newline emitted by `cliPrintLinefeed()` for the rest of the session; the project replies `### ERROR: unavailable\r\n` immediately and introduces no per-line delay. Input `cli_delay` without a value makes iNav reply `CLI delay deactivated\r\n` and clear the delay, while the project replies `### ERROR: unavailable\r\n`.
- Evidence: iNav `src/main/fc/cli.c:1932`, `src/main/fc/cli.c:1941`, `src/main/fc/cli.c:294`, `src/main/fc/cli.c:4780`; project `main/cli/console.c:223`, `main/cli/console.c:653`

### control_profile
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Input `control_profile 2` while the active profile index is 0. iNav calls `setConfigProfileAndWriteEEPROM(1)`, which calls `setConfigProfile(1)`, writes and rereads EEPROM under `suspendRxSignal()`/`resumeRxSignal()`, emits `beeperConfirmationBeeps(2)`, then replies `control_profile 2\r\n`; the project calls `setConfigProfile(1)` and `setControlRateProfile(1)` in RAM only, writes no EEPROM, emits no beeps, and replies zero bytes. Input `control_profile 4` makes iNav reply zero bytes, while the project replies `### ERROR: profile expects <index 0..2>\r\n`.
- Evidence: iNav `src/main/fc/cli.c:3519`, `src/main/fc/cli.c:3528`, `src/main/fc/cli.c:3529`, `src/main/fc/cli.c:4841`, `src/main/fc/config.c:462`, `src/main/fc/config.c:467`; project `main/cli/console.c:2489`, `main/cli/console.c:2504`, `main/cli/console.c:2511`, `main/control/control.c:674`, `main/config/pg.c:620`
