# Performance audit — FC_C6_GY87

Status: audit only. No source or configuration changes are made by this document.
Date: 2026-11-27.
Scope: `FC_C6_GY87` application code, platform HAL, scheduler, and current ELF.
Authority: iNav 8.0.0 (`/home/felix/Downloads/inav`) for placement and hot-path
selection; the ELF and source in this tree for the measurements below.

This document records the current performance debt as evidence, not as a
prediction. It intentionally does not use "hot path" as a reason to leave a
known cost in place: on this MCU every avoidable flash access, 64-bit division,
soft-float call, and blocking wait is debt.

---

## 0. Summary

| Level | Debt | Current evidence |
|---|---|---|
| P0 | Hot application code is not in IRAM | `IRAM_ATTR` count is 0; all app hot functions are at `0x420...` flash |
| P0 | 64-bit division | `__divdi3` 227 static call sites; `__udivdi3` 34 |
| P0 | String-keyed parameter lookup | `paramGet()` linearly scans 384 entries; called in 100 Hz control/nav/RC paths |
| P0 | Soft-float in periodic paths | `__divsf3` 40, `__divdf3` 15, `__mulsf3` 151, `__muldf3` 97 |
| P1 | Blocking I2C/UART/NVS | I2C 2 ms timeout, IBUS TX wait 50 ms, console 100 ms, LP UART 2 s |
| P1 | Scheduler load is wall-clock, not CPU cycles | `lastRunUs = endUs - startUs` includes blocking waits |
| P1 | Fixed-point library still divides | `q15Div/q16Div/q30Div`, `q30Normalize`, `radSinCosQ30` constants |
| P1 | Sensor/bridge float | baro `powf`, MSP airspeed `sqrtf`/float PT1, GPS `sqrtf` |
| P1 | Unused radio/protocol stack | Wi-Fi, 802.15.4, coex, lwIP compiled in; no init call in application |
| P2 | Build/cache policy | `-O2`, no LTO, DIO 80 MHz flash, `-fno-jump-tables`, assertions enabled |

The immediate goal is not an algorithm rewrite. The first goal is to remove
structural costs that multiply every control/navigation cycle:

1. put the hot call chain in IRAM and hot data/tables in DRAM;
2. remove `paramGet("...")` from 100 Hz loops;
3. remove 64-bit division and soft-float from the periodic control/navigation
   path;
4. remove blocking waits from the scheduler task;
5. then profile again and only then tune algorithms.

---

## 1. Baseline

### 1.1 Build and image

| Item | Value |
|---|---|
| HEAD at audit | `c839d6a fc: latch LEDC duty and align disarmed outputs with iNav` |
| ELF | `build_fc/sensor_converter.elf` (2026-11-23 02:37) |
| BIN | `build_fc/sensor_converter.bin` 689,024 B |
| `size` text/data/bss | 681,058 / 7,848 / 609,516 B |
| `.flash.text` | 0x78782 = 493,442 B |
| `.flash.rodata` | 0x1f1c4 = 127,428 B |
| `.iram0.text` | 0xea1c = 59,932 B |
| `.dram0.data` | 0x1d88 = 7,560 B |
| `.dram0.bss` | 0x14cd0 = 85,200 B |
| Compiler | ESP-IDF v5.5.6, RISC-V GCC 14.2.0, `-O2` |
| Target | ESP32-C6FH4, 160 MHz, 4 MiB flash, 441.5 KiB usable SRAM |
| Flash mode | `DIO`, 80 MHz |
| FreeRTOS tick | 1000 Hz |
| Scheduler base | 250 Hz; 1000 Hz when an IBUS task is registered |

The existing bench records in `docs/fc/README.md` and
`docs/fc/task-scheduling-remediation.md` report 56% system load and
`control` 12.6–12.9% on an earlier `-O2` image (656,080 B binary). The current
reported 80% is a different image/measurement and must not be mixed with those
historical numbers. The static debt below is independent of that discrepancy.

### 1.2 Static source scan

An AST scan finds 690 `/` expressions in `main/`; the ELF is the authority for
what survives compilation. The ELF symbol counts below are **static call
sites**, not executions per tick. They identify code paths; the cycle-counter
work in §7 must establish actual execution counts.

---

## 2. P0 — hot application code is in flash

### 2.1 Evidence

`IRAM_ATTR` / `.iram1` usage in `main/`, `esp32c6/`, `hw/`: **0**.

All application hot functions are in `.flash.text`:

```text
controlSlot              0x42008d10
imuSlot                  0x420091de
navSlot                  0x42009282
schedulerTick            0x420...    flash
attitudeUpdate           0x4200d6d4
mixerApply               0x4200ede6
controlRunAttitudeLoop   0x42010eea
rateDynamicsApply        0x42013484
logicConditionUpdateTask 0x42014e0a
calibProcess             0x4201ede6
sensorBusProcessImu      0x42021808
altEstimatorUpdate       0x4202b924
rcOutputProcess          0x42049176
pidUpdate                0x42053384
radSinCosQ30             0x4200bc8a
```

`.iram0.text` contains startup, panic, heap, IDF drivers and coex/Wi-Fi
fragments, but no application hot path. The C6 IRAM/DRAM pool is 441.5 KiB;
current IRAM text is only ~60 KiB. Capacity is not the blocker; placement is.

### 2.2 iNav reference and correction

iNav's placement rules are chip-capability rules, not a single "RAM size"
threshold:

- `src/main/target/common.h` enables `USE_ITCM_RAM` only for `STM32F7` and
  `STM32H7`; only there is `FAST_CODE` defined as `.tcm_code`.
- `src/main/build/build_config.h` defines `FASTRAM` as `.fastram_bss`.
- `src/main/target/link/stm32_flash_f401xd.ld` maps `FASTRAM` to ordinary RAM;
  `FAST_CODE` is empty.
- `src/main/target/link/stm32_flash_f405xg.ld` maps `FASTRAM` and `STACKRAM` to
  CCM; `FAST_CODE` is still empty. F405 has no instruction-capable TCM.
- `src/main/target/link/stm32_flash_f722xe.ld` and F745/H7 link `.tcm_code`
  into ITCM and `FASTRAM` into DTCM/TCM.
- `src/main/target/link/stm32_flash.ld` defines `.fastram_bss` as `NOLOAD`;
  `FASTRAM` is for zero-initialized state, not for initialized constants.

Therefore F401/F405 are not evidence that ">=256 KiB RAM enables FAST_CODE".
The actual iNav criterion is "instruction-capable tightly-coupled RAM". C6 has
instruction-capable IRAM, so `IRAM_ATTR` is the correct equivalent.

iNav's 28 `FAST_CODE` sites are the selection reference:

```text
sensors/gyro.c        gyroUpdateAndCalibrate / gyroFilter / gyroUpdate
sensors/boardalignment.c applySensorAlignment
common/filter.c       pt1FilterApply / pt1FilterApply4 / pt2 / pt3 / biquad
flight/pid.c          applyDBoost / applyItermRelax / pidApplyMulticopterRateController / pidController
flight/mixer.c        writeMotors / mixTable
flight/rate_dynamics.c calculateK / applyRateDynamics
fc/fc_core.c          taskGyro
fc/rc_controls.c      calculateThrottleStatus
scheduler/scheduler.c scheduler
telemetry/sbus2.c     taskSendSbus2Telemetry
common/lulu.c         lulu filter
```

### 2.3 Project mapping

| iNav `FAST_CODE` | Project equivalent |
|---|---|
| `gyroUpdate` / `gyroFilter` | `sensorBusProcessImu`, `imuService`, `gyro_analysis`, `attitudeUpdate` |
| `applySensorAlignment` | `boardRotationApply` / `prepareSample` |
| `pt1FilterApply` / `biquadFilterApply` | `servoFilterApply`, PID/attitude filters |
| `pidController` | `controlRunAttitudeLoop`, `pidUpdate` |
| `applyRateDynamics` | `rateDynamicsApply` |
| `mixTable` / `writeMotors` | `mixerApply`, `mmixApply`, `controlMotorOutputs`, `pwmOutput*` |
| `scheduler` | `schedulerTick`, `selectNextTask` |
| `taskGyro` | `imuSlot` |
| `calculateThrottleStatus` | `rcModesThrottleStickIsLow` and callers |

### 2.4 Hot rodata is also in flash

`.flash.rodata` is ~127 KiB. It contains parameter-name strings, `ATAN_Q30[]`,
and other constants used by hot code. Moving only function text to IRAM does
not remove flash reads performed by those functions.

Required placement:

- hot functions: `IRAM_ATTR` / `.iram1`;
- hot constant tables and decoded configuration: DRAM/IRAM (initialized
  section, not `NOLOAD`);
- parameter-name strings: avoid the string lookup in the hot path entirely;
  cache numeric values in module state.

### 2.5 Unused radio/protocol stack

`sdkconfig.fc_c6_gy87` enables:

```text
CONFIG_ESP_COEX_ENABLED=y
CONFIG_ESP_WIFI_ENABLED=y
CONFIG_IEEE802154_ENABLED=y
CONFIG_LWIP_ENABLE=y
CONFIG_ESP_WIFI_IRAM_OPT=y
CONFIG_ESP_WIFI_EXTRA_IRAM_OPT=y
CONFIG_ESP_WIFI_RX_IRAM_OPT=y
CONFIG_ESP_WIFI_SLP_IRAM_OPT=y
```

No `esp_wifi_init()`, `esp_netif_init()` or 802.15.4 initialization exists in
the application. The code is linked and some of it occupies IRAM. If the FC
does not use radio/network, disable these to free IRAM and reduce cache
footprint. If they are intentionally present for a future feature, budget them
explicitly instead of letting them compete with control code.

---

## 3. P0 — 64-bit division

### 3.1 ELF counts

```text
__divdi3    227
__udivdi3    34
__divsf3     40
__divdf3     15
__mulsf3    151
__muldf3     97
__addsf3    135
__adddf3     71
__subsf3    117
__subdf3     78
sqrtf         8
powf          4
sinf          2
cosf          3
atan2         2
sqrt          3
sin           2
cos           2
```

There are also 135 `div/divu/rem/remu` instructions in the image.

### 3.2 `__divdi3` by function

```text
27  altEstimatorUpdate
19  fwPositionUpdate
10  servoFilterCoeffsInit
10  positionUpdate
 9  rateDynamicsApply
 8  radSinCosQ30
 8  navUpdate
 8  fwAltitudeUpdate
 7  windEstimatorUpdate
 6  autotuneFixedWingUpdate
 5  gyroAnalysisStep
 5  deadReckonPosition
 4  waypointBearingCdeg
 4  positionProjectE7
 4  pidFixedWingGainsUpdate
 4  pidApplyFixedWingRateControllerEx
 4  landBearingCdeg
 4  fwApplyThrottle
 4  cmdMotorMix
 3  pidLevelRateTarget
 3  formatFixedQ
 3  crsfBuildAttitudeFrame
 3  controlRunAttitudeLoop
 3  batteryUpdate
 3  altitudeUpdate
 3  accelPositionDeltaQ16
 2  windEstimatorHorizontalSpeed
 2  updateBatteryVoltage
 2  q30Normalize
 2  pidHorizonRateMagnitude
 2  navLoiterTargetBearingLocalDir
 2  navBearingToLocalCmCdeg
 2  navBearingBetweenLocalCdeg
 2  mmixApply
 2  mixerApply
 2  logicConditionUpdateTask
 2  imuStationary
 2  getAxisRcCommand
 2  finishGyroCalibration
 2  eastCmPerE7
 2  cmdAux
 2  bmp180BaroPoll
 2  attitudeUpdate
 2  attitudeApplyCalibration
 1  waitDetection
 1  renderItem
 1  rcLookup
 1  quatIntegrate
 1  processContinuousServoAutotrim
 1  pidUpdate
 1  pidReduceErrorAccumulator
 1  pidRcCommandToRate
 1  pidItermToMixerUnits
 1  pidGainFromWire
 1  pidFixedWingTPAFactor
 1  navRthLandingDescentRateCmS
 1  navRthGetAltitudeTarget
 1  mahonyUpdateWithMag
 1  mahonySetMagDeclination
 1  magPipelineApplyRaw
 1  levelTrimUpdate
 1  gnssFeedBytes
 1  fwAutolandUpdate
 1  bmp280BaroPoll
```

### 3.3 Constant divisions that the compiler did not optimize

The build is `-O2`; these still call `__divdi3`:

| Source | Expression | Result |
|---|---|---|
| `main/math/fixed.c:247` | `x2 / 6`, `x2 / 120`, `x2 / 5040`, `x2 / 362880` | `__divdi3` |
| `main/math/fixed.c:248` | `x2 / 2`, `x2 / 24`, `x2 / 720`, `x2 / 40320` | `__divdi3` |
| `main/control/rate_dynamics.c:59` | `... / 500` | `__divdi3` |
| `main/control/pid.c:43` | `... / PID_US_PER_S` (1000000) | `__divdi3` |
| `main/control/mixer.c:243` | `... / 1000000` | `__divdi3` |
| `main/control/mixer.c:314` | `... / 100` | `__divdi3` |
| `main/nav/fw_position.c:84` | `... / 1000000` | `__divdi3` |
| `main/nav/alt_estimator.c:68/70` | `/ 1000`, `/ (Q16_ONE * 1000)` | `__divdi3` |
| `main/attitude/quat.c:191` | `... / 2000000` | `__divdi3` |
| `main/telemetry/crsf_telem.c:50/60/71` | `/ 10`, `/ CRSF_RAD10000_SCALE`, `/ 100` | `__divdi3` |

This is not a "the compiler will handle it" case. The ELF proves it did not.

### 3.4 Required direction

- Replace constant divisions with precomputed reciprocal/Q scale/shift and
  verify the generated code with `objdump`.
- Cache `rateDynamicsKQ32` per profile/dt instead of recomputing per axis/tick.
- Precompute `altDivRoundS64` denominators, `pt1Alpha` constants, `pidDtQ16`,
  mixer `/100` and `/1000000` scales.
- Use 32-bit intermediates where the range is proven; do not default to
  `int64_t / int64_t`.
- For variable denominators (`q30Normalize`, `rateDynamicsRatioQ32`,
  `fwPosition` `ti/td`), use a reciprocal, Newton step, or a bounded 32-bit
  path; never leave `__divdi3` in a 100 Hz loop.

---

## 4. P0 — `paramGet()` in periodic paths

### 4.1 Implementation cost

`main/config/param.c`:

```c
#define PARAM_MAX_ENTRIES 384

static int findIndex(const char *name)
{
    for (int i = 0; i < s_count; ++i) {
        if (nameEquals(s_table[i].name, name)) {
            return i;
        }
    }
    return -1;
}
```

Every `paramGet()` is a linear scan of up to 384 entries, with a character
comparison against names in flash. There is no hash or sorted index.

### 4.2 100 Hz call sites

| Module | Approximate calls per tick |
|---|---:|
| `main/nav/fw_throttle.c` | 10+ `paramOr()` |
| `main/nav/fw_altitude.c` | 6+ `paramOr()` |
| `main/nav/fw_position.c` | 6 `paramOr()` |
| `main/nav/nav.c` | many `navParamOr()` |
| `main/control/control.c` | `controlInclination()`, turn-assist values |
| `main/rc/rc_output.c` | `small_angle`, `prearm_timeout` |
| `main/fc/legacy_config.c` | `getThrottleIdleValue()` does 2 |
| `main/fc_main.c` | landing-detector parameters |
| `main/control/level_trim.c` | `paramGet()` |
| `main/control/pid_autotune.c` | `paramOr()` |

A conservative estimate of 30 lookups at 100 Hz is 1,152,000 `nameEquals`
calls/s, each reading flash-resident strings. This is a larger candidate than
most individual divisions.

### 4.3 Required direction

- Cache module configuration in RAM and refresh only on `paramChangeCount()`,
  following the pattern already used by `rcOutputRefreshConfig()` and
  `controlRefreshCachedConfig()`.
- Remove `paramGet("...")` from `fw_throttle`, `fw_altitude`, `fw_position`,
  `nav.c`, `controlInclination`, `getThrottleIdleValue`, `rcOutputSmallAngleState`
  and the landing detector.
- Cache `small_angle` and its cosine; cache `min_command`, `max_throttle` and
  idle; cache `max_angle_inclination`; cache `nav_*` values.
- If string lookup remains in a non-periodic path, use a sorted/hash index; do
  not leave the linear scan in a control loop.

---

## 5. P0/P1 — soft-float and libm

### 5.1 Periodic paths

| Location | Evidence | Rate |
|---|---|---:|
| `main/protocol/msp/msp_sensor.c:318` | `float dt`, float PT1 | 100 Hz via `fcBridgeProcess` |
| `main/bridge/msp_to_crsf.c:67` | `sqrtf(2*dp/rho)` | 100 Hz |
| `main/fc/legacy_config.c:365` | `(float)(...)/100.0f` | 100 Hz |
| `main/rc/rc_output.c:658` | `cosf()` | 100 Hz |
| `main/fc/logic_condition_engine.c:584-590` | `sin/cos/tan(double)` | 100 Hz when condition active |
| `main/fc/input_table.c:77` | `throttleScale * 65536.0f` | 100 Hz via `mixerApply` |
| `main/sensors/barometer.c:38` | `powf()` | baro update (~10 Hz) |
| `main/sensors/barometer.c:65` | `powf()` | boot calibration |
| `main/nav/gps_msp.c:72` | `sqrtf()` | GPS update |
| `main/protocol/msp/msp_sensor.c:406` | `sqrtf()` | airspeed injection |
| `main/sensors/calibration.c` | float/double matrix/statistics | calibration only |

### 5.2 Static call volume

```text
calibProcess:            55 __addsf3, 25 __mulsf3, 6 __divsf3, 6 __subsf3
renderItem:               9 __mulsf3, 7 __divsf3, 5 __addsf3, 3 __subsf3
baroCalculateAltitude:    5 __divsf3, 3 __mulsf3, 3 __addsf3
logicConditionUpdateTask: 6 __muldf3
mspSensorUpdate:          2 __divsf3, 2 __addsf3
acceptAirspeed:           6 __addsf3, 6 __subsf3, 3 __mulsf3
rcOutputProcess:          2 __mulsf3
```

`calibProcess` is mostly calibration-time code, but `feedMagSample`/`calibProcess`
are still called from the 100 Hz control slot; during calibration the control
task can be starved. `renderItem` is on-demand OSD, not a periodic path, but it
keeps float/libm dependencies in the image.

### 5.3 Required direction

- `mspSensorUpdate`: Q16 PT1; precompute `dt` and `RC`.
- `bridgeMspToCrsf` and `mspSensorCalculateAirspeedCms`: fixed-point sqrt or LUT.
- `getThrottleIdleValue`: integer `range * idle / 100`, cached.
- `rcOutputSmallAngleState`: cache `cos(small_angle)`; no `cosf` in the loop.
- `logicCondition`: `radSinCosQ30`/LUT; no `double`.
- `inputTableBuild`: convert `throttleScale` to Q16 only on configuration change.
- `baroCalculateAltitude`: integer approximation or table; move calibration
  `powf` to a one-shot cold path.
- `gps_msp`: `sqrtI64` or fixed-point sqrt.
- Calibration: integer math, or a separate low-priority task that never runs in
  the control slot.

---

## 6. P1 — blocking I/O and wall-clock load

### 6.1 I2C

`esp32c6/hal_i2c.c`:

```c
#define I2C_TIMEOUT_MS 2
i2c_master_transmit_receive(..., I2C_TIMEOUT_MS);
```

`imuService()` reads the IMU synchronously in the 250 Hz slot. A 2 ms timeout
is four times the 500 µs period; normal 400 kHz transactions also consume bus
time. The scheduler's `lastRunUs` includes this wait, so it appears as CPU load
even when the CPU is blocked.

### 6.2 UART

- `uartWriteIBUS()` waits `uart_wait_tx_done(..., 50 ms)`.
- IBUS master runs at 1 kHz; a 32-byte frame at 115200 is ~2.8 ms. The task
  cannot sustain 1 kHz while waiting for TX done.
- `halConsoleWrite()` has a 100 ms frame budget and 20 ms chunk waits.
- LP UART write retries with `vTaskDelay(1)` for up to 2 s.
- `serialPlatformWrite()` loops on `uart_write_bytes()` without yielding.

### 6.3 NVS/flash

`hal_storage.c` and `hal_boot_record.c` call `nvs_commit()`. NVS writes can
stall flash/cache and must not run inside the control/navigation slot.

### 6.4 Scheduler measurement

`main/sched/scheduler.c`:

```c
task->lastRunUs = endUs - startUs;
task->loadBusyUs += task->lastRunUs;
```

This is wall time, not CPU cycles. Blocking I2C/UART/NVS is counted as busy.
The reported 80% must be separated into:

- actual CPU cycles;
- blocked/waiting time;
- task wall time.

### 6.5 Required direction

- I2C: reduce transactions, use FIFO/burst reads, lower timeouts, measure
  failure/recovery; do not retry in the control task.
- IBUS: interrupt/DMA or protocol-rate task; never wait 50 ms in a 1 kHz task.
- Console/LP UART: enqueue into a ring from the scheduler; drain in a separate
  low-priority task.
- NVS: move all writes out of the control/navigation slot.
- Scheduler: use `esp_cpu_get_cycle_count()` / `mcycle` for CPU time, and
  report blocked time separately.

---

## 7. P1 — scheduler and load accounting

`selectNextTask()` computes `age = (nowUs - lastStartUs) / periodUs` per task
per tick. At 250 Hz and 11 tasks this is small compared with the other debts,
but it is still an avoidable 32-bit division. `updateLoadWindow()` uses 64-bit
division once per second; it is not hot, but it is part of the same class.

Required direction:

- store a reciprocal/period scale at registration and use multiply/shift for
  `age`;
- replace the one-second 64-bit division with a fixed-point ratio;
- keep `schedulerRun()` as `vTaskDelay(1)` (not a busy wait);
- measure actual CPU cycles per task and per slot, not only wall time.

---

## 8. P1/P2 — fixed-point library and other modules

### 8.1 Fixed-point core

| Location | Debt |
|---|---|
| `main/math/fixed.c:67/85/103` | `q15Div/q16Div/q30Div` use 64-bit `/` |
| `main/math/fixed.c:131` | `q15FromRat` uses 64-bit `/`; called from Mahony at 250 Hz |
| `main/math/fixed.c:247-248` | `radSinCosQ30` polynomial coefficients compile to `__divdi3` |
| `main/math/fixed.c:348` | `q30Normalize` performs four 64-bit divisions at 250 Hz |
| `main/math/fixed.c:169/186/198` | `q15Sqrt`, `q30SqrtFromSq`, `sqrtI64` bit loops |
| `main/math/fixed.c:282` | `radAtan2` 20 CORDIC iterations; nav/waypoint hot |
| `ATAN_Q30[]` | constant table in flash, read during CORDIC |

Required direction:

- replace `q30Normalize` division with a reciprocal/Newton path;
- replace `radSinCosQ30` coefficient divisions with Q30 constant multiplies;
- make `q15FromRat` take a precomputed reciprocal or use a 32-bit path;
- move `ATAN_Q30` to DRAM/IRAM if `radAtan2` remains hot;
- keep `q15Div/q16Div/q30Div` for cold paths only, or document their callers.

### 8.2 PWM

`esp32c6/hal_pwm.c:91` computes:

```c
duty = (uint32_t)(((uint64_t)pulseUs * (maxDuty + 1)) / periodUs);
```

`periodUs` is fixed per timer. Precompute the scale per timer; the hot path
should be multiply + shift, not `__udivdi3`.

### 8.3 Other periodic/cold debts

| Location | Debt | Rate/impact |
|---|---|---|
| `main/telemetry/crsf_telem.c:50/60/71` | 3 `__divdi3` | 100 Hz |
| `main/control/servo_filter.c:50-54` | 10 `__divdi3` in coefficient init | init/reconfig |
| `main/sensors/barometer.c` | float state, `powf` | 10 Hz + boot |
| `main/sensors/calibration.c` | float/double matrix/statistics | calibration; code size |
| `main/osd/osd.c` | `sinf/cosf`, float, `snprintf("%f")` | on-demand OSD |
| `main/protocol/msp/msp_fc.c` | `sqrt(double)`, `atan2(double)` | MSP command |
| `main/nav/nmea.c` | `/100`, `%100`, `/60` | GPS parse ~10 Hz |
| `main/nav/ubx_cfg.c` | `/navHz` | configuration |
| `main/sensors/battery.c` | 3 `__divdi3` | 50 Hz |
| `main/control/pid_autotune.c` | variable divisions | autotune |
| `main/nav/fw_autoland.c` / `fw_launch.c` | variable divisions | autoland/launch |
| `main/rc/failsafe.c:543` | `0xFFFFu / minimum` | 100 Hz |
| `main/cli/console.c` `formatFixedQ` | 3 `__divdi3` | CLI |
| `main/protocol/msp` `cmdSet` | 3 `__udivdi3` | CLI |
| `main/nav/alt_hold.c:196/200/244` | variable/constant divisions | 100 Hz |
| `main/nav/fw_throttle.c:36/42/104` | `/1e6`, `/Q16_ONE` | 100 Hz |
| `main/nav/fw_altitude.c:70/76/81/150` | `/1e6`, variable | 100 Hz |
| `main/nav/fw_position.c:84/196/213` | `/1e6`, variable | 100 Hz |
| `main/control/level_trim.c:182` | `/ (Q16_ONE * 1e6)` | 100 Hz |
| `main/control/servo_autotrim.c:182` | variable division | 10 Hz |
| `main/fc/input_table.c:77` | float `throttleScale` per frame | 100 Hz |

---

## 9. Build, flash, and configuration

| Item | Current | Debt |
|---|---|---|
| Optimization | `-O2`, no LTO | cross-module inlining/removal of soft-float not used |
| Flash mode | DIO 80 MHz | not QIO/QPI; cache behavior worse |
| Jump tables | `-fno-jump-tables` | switches become branches |
| Switch conversion | `-fno-tree-switch-conversion` | possible code growth |
| Assertions | `CONFIG_COMPILER_OPTIMIZATION_ASSERTIONS_ENABLE=y` | production assertions |
| Log level | `CONFIG_LOG_DEFAULT_LEVEL_INFO` | logging/formatting can enter hot paths |
| FreeRTOS tick | 1000 Hz | only IBUS needs it; otherwise 250 Hz |
| Wi-Fi/802.15.4/coex/lwIP | enabled, no application init | code/IRAM footprint |
| `ESP_WIFI_*_IRAM_OPT` | enabled | IRAM consumed by unused radio code |
| Hot rodata | `.flash.rodata` | function IRAM placement alone is insufficient |

Required direction:

- disable unused radio/network/coex features or budget them explicitly;
- evaluate QIO, LTO, assertion level, and 250 Hz tick after correctness is
  stable;
- keep `-O2` until measurements show otherwise; do not use `-O3` as a
  substitute for placement.

---

## 10. Remediation order

### 10.1 P0 — structural baseline

1. Add `IRAM_ATTR` to the hot call chain listed in §2.3 and the scheduler/IMU/
   control/nav entry points. Move the entire chain, not only the entry.
2. Move hot constant tables and decoded configuration to DRAM/IRAM; remove
   `paramGet("...")` from 100 Hz loops.
3. Remove `__divdi3`/`__udivdi3` from control/navigation: precompute scales,
   cache rate-dynamics coefficients, replace constant divisions.
4. Remove soft-float from 100 Hz bridge/RC/logic/input paths.
5. Disable unused Wi-Fi/802.15.4/coex/lwIP and free IRAM.

### 10.2 P1 — blocking and measurement

1. Separate CPU cycles from blocked time in the scheduler.
2. Move I2C/UART/NVS waits out of the scheduler task; fix IBUS 1 kHz TX wait.
3. Replace fixed-point library's internal 64-bit divisions where called at
   250 Hz.
4. Replace baro `powf`, GPS/airspeed `sqrtf`, and RC `cosf` with fixed-point.

### 10.3 P2 — algorithms and build

1. Re-profile the structural baseline with cycle counters.
2. Only then tune filter order, control period, LUT/approximation, and
   compiler flags.
3. Re-run host tests and bench acceptance after each placement change.

---

## 11. Acceptance gates

### 11.1 Code placement

- All 100/250 Hz functions listed in §2.3 have addresses in `0x408...`, not
  `0x420...`.
- `.flash.text` contains no `controlSlot`, `navSlot`, `imuSlot`,
  `schedulerTick`, `controlProcess`, `rateDynamicsApply`, `mixerApply`,
  `rcOutputProcess`, `attitudeUpdate`, `altEstimatorUpdate`.
- Hot rodata (`ATAN_Q30`, parameter names used in hot code) is not read from
  `.flash.rodata`.

### 11.2 ELF symbol gates

For hot object files, `nm -u` must not show:

```text
__divdi3 __udivdi3 __divsf3 __divdf3 __mulsf3 __muldf3
powf sinf cosf sqrtf
```

Cold boundaries must be listed explicitly; "hot path" cannot be used as a
verbal exception.

### 11.3 Parameter lookup

- `main/control`, `main/nav`, `main/rc`, `main/fc_main` 100 Hz paths contain no
  `paramGet("...")`.
- Values are refreshed through `paramChangeCount()` into module state.

### 11.4 Timing

- Use `esp_cpu_get_cycle_count()`/`mcycle`, not wall-clock percentages.
- Record per-slot cycles for `imu`, `nav`, `control`, `serial`, `telemetry`,
  `housekeeping`.
- Initial target: control + nav 100 Hz below 25% of 160 MHz, IMU 250 Hz below
  20%, with margin for interrupts and serial.

### 11.5 Existing fixed-point gate

`tools/check_fixed.sh` currently exits 1. Fix it and extend it:

- `main/nav/gps_msp.c` `sqrtf`
- `main/sensors/barometer.c` float/`powf`
- `main/sensors/calibration.c` float/double
- `main/protocol/msp/msp_sensor.c` pi definition outside `units.h`

Add ELF checks for `__divdi3`, `__udivdi3`, `__divsf3`, `__divdf3` in hot
objects, not only source-level float checks.

---

## 12. Measurement plan and open questions

1. Rebuild and record the exact image under test; do not mix the current 80%
   report with the 56%/12.6% historical records.
2. Add cycle counters around each scheduler callback and inside the control/
   nav slot; report CPU cycles separately from blocked time.
3. Capture `nm -n` / `objdump` addresses before and after IRAM placement.
4. Measure I2C transaction time and UART wait time on the bench; confirm which
   part of the 80% is blocked rather than executing.
5. Re-run the full-range numerical comparison after replacing divisions and
   float paths; no performance change is accepted if it changes iNav semantics.
6. Verify IRAM budget after moving the hot chain; the C6 IRAM/DRAM pool is
   shared, so code placement reduces available data RAM.
7. Decide QIO/LTO/tick/assertion changes only after the structural baseline is
   measured.

---

## Appendix A — static call-site counts

The counts below are from:

```text
riscv32-esp-elf-nm -C build_fc/sensor_converter.elf
riscv32-esp-elf-objdump -d --no-show-raw-insn build_fc/sensor_converter.elf
```

They are static call sites, not runtime executions. The `__divdi3` per-function
list is in §3.2. The soft-float per-function callers are summarized in §5.2.

## Appendix B — source locations for constant divisions

See §3.3. The list is not exhaustive; it records the divisions that the ELF
proves remain as `__divdi3` despite constant operands.

## Appendix C — iNav placement references

```text
src/main/target/common.h:19-28
src/main/build/build_config.h:43-51
src/main/target/link/stm32_flash_f401xd.ld:38
src/main/target/link/stm32_flash_f405xg.ld:30-39
src/main/target/link/stm32_flash_f722xe.ld:46
src/main/target/link/stm32_flash.ld:132-139
src/main/sensors/gyro.c:455,502,579
src/main/sensors/boardalignment.c:112
src/main/common/filter.c:80,93,136,169,270,287,302
src/main/flight/pid.c:692,845,861,1170
src/main/flight/mixer.c:373,498
src/main/flight/rate_dynamics.c:31,49
src/main/fc/fc_core.c:866
src/main/fc/rc_controls.c:114
src/main/scheduler/scheduler.c:208
```

`FAST_CODE` is empty on F401/F405; `.tcm_code` is used only on F7/H7. `FASTRAM`
is `.fastram_bss` (`NOLOAD`) and is for zero-initialized state, not constants.
