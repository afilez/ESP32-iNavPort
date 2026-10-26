# F1 / F1b

Input revision: `docs/fc/components/f1-fixed-point-core.md` §6/§7 (2026-10-22)
Board: ESP32-C6, 160 MHz, `/dev/ttyACM0` USB Serial/JTAG
Harness: `bench/f1_bench/` (separate IDF project, does not touch the bridge
firmware), 20 rounds, values stable

Method: `esp_cpu_get_cycle_count()` around a loop of N calls, minus a measured
empty-loop baseline of the same iteration count. One figure = one out-of-line
call including saturation.

| Function | Measured cycles | Former estimate |
|---|---|---|
| q15Mul | 20 | 3 |
| q15Mac | 27 | 4 |
| q30Mul | 27 | 8 |
| q16Mul | 29 | 8 |
| q15Div | 147 | 30-60 |
| q16Div | 152 | 30-60 |
| q15Sqrt | 199 | 120 |
| q30SqrtFromSq | 751 | 200 |
| radAtan2 | 974 | 120 |
| radSinCos | 783 | 160 |
| q30Normalize | 1480 | 300 |

The same run was repeated with the repository's DEBUG (`-Og`) profile:
q15Mul 34, q15Mac 65, q30Mul 43, q16Mul 45, q15Div 162, q16Div 172,
q15Sqrt 232, q30SqrtFromSq 701, radAtan2 1138, radSinCos 918,
q30Normalize 1544.

System budget (conservative `-Og` values, see `f1` §6.1): the 500 Hz attribute
callback is about 7744 cycles = 2.4% of the 320000-cycle period. Control at
100 Hz ~0.16%, navigation at 10 Hz ~0.02%, UART/telemetry ~0.1%: whole
firmware CPU around 2.7%. The MPU6050 read costs 0.39 ms of wall time per 2 ms
(19.5%) and is interrupt-driven, leaving 1.6 ms of deadline margin. Flash
5992 B at `-Og`; F1 has no RAM data/bss.

Linked image: `riscv32-esp-elf-objdump -d` shows no call to `__addsf3`,
`__mulsf3`, `__divsf3` or `__subsf3` from F1 code; F1 symbols resolve to
integer code (`q15Mul`, `q30Mul`, `radAtan2`, `radSinCos`, `q30Normalize`,
`q30SqrtFromSq`, `fix16_sqrt`). Soft-float symbols exist in libgcc for printf
formatting and are not reachable from F1.

Conclusion: the original §6 numbers were inline/32-bit estimates and are not
reachable for the out-of-line API. §6 is replaced by the measured table, and
the gate is the loop budget, which has more than 20x headroom. No interface
change and no caller-side arithmetic.

Next: component complete. G-F1b evidence archived; V1 attitude work may start.
Open questions: none.
