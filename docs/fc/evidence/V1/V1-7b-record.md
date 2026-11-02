# V1-7b on-target record

Date: 2026-10-27 (Asia/Shanghai)
Board: ESP32-C6FH4, MAC `7c:0c:5f:d0:82:c8`, 160 MHz, 4 MiB flash
Firmware: `FC_GY87`, IDF v5.5.6, `CONFIG_COMPILER_OPTIMIZATION_PERF=y` (`-O2`)
Link: USB Serial/JTAG `/dev/ttyACM0` (CLI entered with `#`)

## Method

A synthetic 250 Hz tone (8-sample table at the 2 kHz push cadence) is fed to
axis 0; the other axes stay zero. 4096 cycles fill the window, then four
128-cycle windows are checked. One analysis stage runs per 2 kHz gyro cycle;
twelve cycles cover all three axes over 6 ms. `platformMicros()` is
`esp_timer_get_time()`.

The r77 fix adds a noise floor of one sixteenth of the strongest bin and keeps
void peaks at the end of the sorted array. Without it, low-amplitude quantisation
spurs entered the top-three slots, the real 250 Hz peak changed slots between
windows, and the per-slot PT1 state oscillated.

## Raw output (`-O2`)

```
m5 tone peak bin 16 value 6047 centre 250 Hz (expected bin 16 / 250 Hz)
m5 block 0 bin 16 centre 250 Hz
m5 block 1 bin 16 centre 250 Hz
m5 block 2 bin 16 centre 250 Hz
m5 block 3 bin 16 centre 250 Hz
m5 cycle 108.505 us, avg stage 9.042 us, share 1.8% of 6 ms
m5 apply avg 2.078 us/sample, errors 0 clips 0
m5 result stage<=20us:PASS share<=3%:PASS centres:PASS
```

## Result

| Criterion | Result |
|---|---|
| Single FFT stage <= 20 us | **PASS** (9.042 us) |
| Gyro-cycle CPU <= 3% | **PASS** (1.8% of the 6 ms window) |
| Notch centre follows synthetic tone | **PASS** (bin 16, 250 Hz, four windows) |
| No sustained oscillation | **PASS** (centre unchanged over four windows) |

V1-7b is closed by this record. The bench hook and CLI command used for the
capture are diagnostic-only and are not part of the integration tree.
