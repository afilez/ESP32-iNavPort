# verify-g02 — counterexample verification

### defaults
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `defaults noreboot`. iNav: prints "Resetting to defaults", calls `resetEEPROM()` then `writeEEPROM()` unconditionally, and only skips `cliReboot()`; after a power cycle `diff` reports no changed settings because the reset set is already in EEPROM. Project: resets the RAM modules, then `if (noreboot) { return true; }` executes before `storageSaveForce()`, so no storage write happens; after a power cycle `get`/`diff` still report the pre-command values. Stored state differs.
- Evidence: iNav src/main/fc/cli.c:3674 `resetEEPROM();`, cli.c:3676 `writeEEPROM();`, cli.c:3683 `if (!checkCommand(cmdline, "noreboot"))`; project main/cli/console.c:3461-3466 reset calls, console.c:3468 `if (noreboot) {`, console.c:3471 `if (!storageSaveForce())` (unreached on the noreboot path).

### diff
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `diff control_profile`. iNav: `printConfig` matches `control_profile`, sets `dumpMask = DUMP_CONTROL_PROFILE`, and emits only the control-profile section (plus its headers and the trailing save hash); project: `startDump` accepts only master/profile/rates/battery_profile/all, so `control_profile` reaches `writeStr(CLI_UNAVAILABLE)`, the reply is `### ERROR: unavailable\r\n`, and no dump lines are emitted. Reply bytes and emitted section set differ.
- Evidence: iNav src/main/fc/cli.c:4336 `checkCommand(cmdline, "control_profile")`, cli.c:4553 `printConfig(cmdline, true);`; project main/cli/console.c:3337-3341 accepted token list, console.c:3349 `writeStr(CLI_UNAVAILABLE);`, console.c:3369 `return startDump(true, argc, argv);`.

### eleres_bind
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `eleres_bind` on an in-tree iNav build, where `USE_RX_ELERES` is defined by no target or source file: the table row is not compiled, `cliProcess` finds no match and prints `### ERROR: Unknown command, try 'help'`; project matches the row and `cmdStub` prints `### ERROR: unavailable\r\n`. Reply bytes differ. Note: the iNav handler `cliEleresBind` has no definition anywhere in the tree, so if `USE_RX_ELERES` were forced on the iNav build would fail to link and no runtime reply for the gated-on case exists.
- Evidence: iNav src/main/fc/cli.c:4787-4789 `#ifdef USE_RX_ELERES` + `CLI_COMMAND_DEF("eleres_bind", NULL, NULL, cliEleresBind)`, cli.c:5004 `cliPrintError("Unknown command, try 'help'");`; project main/cli/console.c:234 `{ "eleres_bind", cmdStub, "" },`, console.c:649-655 `cmdStub` writing `CLI_UNAVAILABLE`.

### feature
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `feature l`. iNav: `len = 1`, `sl_strncasecmp("l", "list", 1) == 0` holds, so it prints `Available: ` followed by every non-empty `featureNames[]` entry. Project: `argv[1]` is compared against `"list"` with full-string equality, fails, then the name loop compares `"l"` against full feature names, finds nothing, and replies `### ERROR: Invalid name\r\n`. Reply bytes differ. Second input `feature ai`: iNav prefix-matches `AIRMODE` (first 2 characters) and sets the feature bit; project replies `### ERROR: Invalid name\r\n` and changes no state.
- Evidence: iNav src/main/fc/cli.c:3059 `static void cliFeature(char *cmdline)`, cli.c:3075 `sl_strncasecmp(cmdline, "list", len) == 0`, cli.c:3097 `cliPrintErrorLine("Invalid name");`; project main/cli/console.c:1317 `asciiEqualsIgnoreCase(argv[1], "list")`, console.c:1330-1332 full-name comparison loop, console.c:1336 `writeStr("### ERROR: Invalid name\r\n");`.

### flash_info
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `flash_info` on an in-tree iNav target defining `USE_FLASHFS` (e.g. SPARKY2): iNav calls `flashGetGeometry()` and replies with `Flash sectors=..., sectorSize=..., pagesPerSector=..., pageSize=..., totalSize=...`, the `Paritions:` list, and `FlashFS size=..., usedSize=...`; project (ESP32-C6 build) matches the unguarded row to `cmdStub` and replies only `### ERROR: unavailable\r\n`. Reply bytes differ; part of this difference is the compared target hardware/build gating (iNav FC target with an external flash filesystem vs the C6 board, whose console exposes no flash geometry query).
- Evidence: iNav src/main/fc/cli.c:2673-2704 `cliFlashInfo` with `flashGetGeometry()` and `FlashFS size=` line, gate at cli.c:4801 `CLI_COMMAND_DEF("flash_info", ...)`, src/main/target/SPARKY2/target.h:58 `#define USE_FLASHFS`; project main/cli/console.c:240 `{ "flash_info", cmdStub, " - show flash chip info" },`, console.c:649-655 `cmdStub`.

### flash_write
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input `flash_write 4096 hello` on SPARKY2 (`USE_FLASHFS` + `USE_FLASH_TOOLS`): iNav parses address 4096, sets `text` to `" hello"` (leading space, 6 bytes), seeks, writes 6 bytes into the flash filesystem, prints `Try to write 6 bytes at 4096.`, flushes, then prints `Wrote 6 bytes at 4096.`; the flashfs stored content changes. Project: `cmdStub` replies `### ERROR: unavailable\r\n`, performs no address parse and no flashfs write, so stored state is untouched.
- Evidence: iNav src/main/fc/cli.c:2775 `static void cliFlashWrite(char *cmdline)`, cli.c:2784 `flashfsWrite((uint8_t*)text, strlen(text), true);`, cli.c:2786 `flashfsFlushSync();`, gate at cli.c:4802-4805, src/main/target/SPARKY2/target.h:58 and :60; project main/cli/console.c:242 `{ "flash_write", cmdStub, "\r\n\t<address> <message>" },`, console.c:649-655 `cmdStub`.
