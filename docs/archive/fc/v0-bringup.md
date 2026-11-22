> Historical record. Superseded; not a current source.

# V0 — Board Bring-up and Sensor Observability

Status: draft for approval
Parent: `docs/fc_development_scheme.md` §6 V0 (program scheme)
Predecessor: none
Successor: V1 (fixed-point attitude)

This document is the implementation-level scheme for V0. It answers what the
board can do at the end, which interfaces are fixed, which files change, and
how each checkpoint is verified. It does not contain the day-by-day plan; that
is derived from this document.

---

## 1. Goal and runnable increment

At the end of V0 the board:

- boots as `FC_C6_GY87`,
- keeps the existing bridge behaviour (CRSF receive, MSP airspeed, CRSF
  telemetry, safe PWM output),
- detects MPU6050, BMP180 and the magnetometer on one I2C bus,
- exposes live raw samples and health counters from the console.

Nothing is estimated, filtered or controlled. V0 is the sensor and plumbing
layer only.

Runnable increment: flash the board, open the USB Serial/JTAG port, type
`sensors`, and see three device IDs plus changing raw values. Disconnect the
IMU and see the error counter increase instead of a hang.

### 1.1 V0 is not a prerequisite for manual control

Manual control (RC -> mixer -> PWM, ARM gating, RC-loss failsafe) needs no I2C
device, no attitude estimate and no V0 checkpoint, so V4's manual-control track
is accepted on its own evidence and does not wait for this milestone; see
`v4-control.md` §4. V0 remains the prerequisite for the stabilisation track
(V1 -> V2 -> V3 -> the stabilisation part of V4), because V1 has no attitude
source without the sensor stack.

---

## 2. Scope boundary

### 2.1 In scope

| Area | Included |
|---|---|
| Build | `FC_C6_GY87` Kconfig choice, target macros, platform macro mapping, CMake sources and requirements |
| Boot | `fcMain()` entry that runs the bridge base plus the sensor stack |
| Console | USB Serial/JTAG text console, line editor, command dispatch |
| I2C | HAL, bus init at 400 kHz, address probe |
| IMU | MPU6050 init, 14-byte burst read, raw Q15 sample |
| Barometer | BMP180 ID, calibration read, non-blocking conversion state machine |
| Magnetometer | QMC5883L / HMC5883L ACK probe, 6-byte burst read |
| Scheduling | periodic callback at 500 Hz, monotonic time |
| Diagnostics | per-device sample/error counters, `i2cscan`, `sensors`, `pwm` |
| Regression | bridge behaviour unchanged on this target |

### 2.2 Out of scope

| Excluded | Reason |
|---|---|
| Attitude estimation | V1 |
| Calibration | V3 |
| Parameter persistence | V2 |
| Control and navigation | V4 / V5 |
| Interrupt or DMA I2C | Polled transfers are sufficient at 500 Hz; see §5 |
| LP core changes | The 8 KB reserve is full; the LP path is reused as-is |

---

## 3. Interface contracts

Names follow the existing `hal*` / `camelCase` style.

### 3.1 I2C HAL (`hw/hal_i2c.h`)

```c
typedef struct {
    uint8_t  port;      /* logical bus index, 0 on this target */
    uint8_t  sda;
    uint8_t  scl;
    uint32_t hz;        /* 400000 */
} hal_i2c_config_t;

bool halI2cInit(const hal_i2c_config_t *cfg);
bool halI2cProbe(uint8_t addr7);
bool halI2cWrite(uint8_t addr7, const uint8_t *data, size_t len);
bool halI2cRead(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len);
```

Rules:

- `main/` uses only this header; it never includes `driver/i2c_master.h`.
- Every call returns `bool`; a timeout is a `false`, not a retry loop inside
  the HAL. Retry policy belongs to the sensor driver.
- The HAL owns the bus lock; calls are not re-entrant.

### 3.2 Sensor API (`main/sensors/*.h`)

```c
typedef struct {
    int16_t  ax, ay, az;   /* Q15, sensor LSB */
    int16_t  gx, gy, gz;   /* Q15, sensor LSB */
    uint32_t timestampMs;
} imuSample_t;

typedef struct {
    int32_t  pressurePa;
    int16_t  temperatureCentiC;
    uint32_t timestampMs;
} baroSample_t;

typedef struct {
    int16_t  mx, my, mz;   /* Q15, sensor LSB */
    uint32_t timestampMs;
} magSample_t;

bool mpu6050Init(void);
bool mpu6050Read(imuSample_t *out);

bool bmp180Init(void);
bool bmp180StartConversion(void);      /* non-blocking */
bool bmp180ReadResult(baroSample_t *out);

bool qmc5883lInit(void);
bool qmc5883lRead(magSample_t *out);
bool hmc5883lInit(void);
bool hmc5883lRead(magSample_t *out);
```

Rules:

- Drivers never call `halI2c*` directly from a periodic callback; the sensor
  bus owns the schedule.
- `*Read` returns `false` on timeout or NACK and does not update `out`.
- Device detection is `halI2cProbe` for QMC5883L, register ID for the others.

### 3.3 Scheduler (`hw/platform.h` extension)

```c
typedef void (*platformPeriodicFn)(void *arg);

bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg);
bool platformPeriodicStop(void);
uint32_t platformMicros(void);
```

Rules:

- The C6 implementation uses `esp_timer` for the 500 Hz callback; the callback
  must not block.
- `platformMillis()` stays as-is (1 kHz tick) and is used for timestamps.
- The STM32 implementation returns `false`; this target is C6-only.

### 3.4 CLI (`main/cli/cli.h`)

| Command | Output |
|---|---|
| `help` | command list |
| `i2cscan` | addresses that ACK |
| `sensors` | device IDs, sample counters, error counters, last raw sample |
| `pwm <ch> <us>` | applies a pulse for bench testing, prints the applied value |
| `reset` | prints the stored reset reason and restarts |

Rules:

- One command per line, whitespace separated, no quoting.
- Unknown command prints `error: unknown command`.
- The CLI runs in the housekeeping task and never blocks the attitude path
  (which does not exist yet in V0).

---

## 4. Work breakdown

| ID | Change | Files | Verification |
|---|---|---|---|
| V0.0 | Build binding and entry | `main/Kconfig.projbuild`, `main/target_config.h`, `main/platform_def.h`, `main/CMakeLists.txt`, `main/main.c`, `main/fc_main.c/.h` | `idf.py build`; `idf.py menuconfig` lists `FC_C6_GY87`; no silent fallback |
| V0.1 | Boot banner and console router | `main/fc_main.c`, `main/cli/console.c/.h`, `hw/hal_console.h`, `esp32c6/hal_console.c` | flash; serial shows target, reset reason, banner |
| V0.2 | I2C HAL and probe | `hw/hal_i2c.h`, `esp32c6/hal_i2c.c`, `main/cli/cli.c` | `i2cscan` shows 0x68, 0x77, and 0x0D or 0x1E |
| V0.3 | MPU6050 | `main/sensors/mpu6050.c/.h`, `test/spec/test_mpu6050.c` | `sensors` shows gyro/accel changing |
| V0.4 | BMP180 | `main/sensors/bmp180.c/.h`, `test/spec/test_bmp180.c` | `sensors` shows temperature and pressure |
| V0.5 | Magnetometer | `main/sensors/qmc5883l.c/.h`, `hmc5883l.c/.h` | `sensors` shows present/absent correctly |
| V0.6 | 500 Hz schedule and counters | `hw/platform.h`, `esp32c6/platform.c`, `main/sensors/sensor_bus.c/.h`, `test/spec/test_sensor_bus.c` | counters stable for 1 min |
| V0.7 | 10-minute run | none | sample count within 1% of 300 000 |
| V0.8 | Bridge regression | `main/rc/rc_output.c/.h` signature extension | CRSF channels, MSP airspeed, 0x0A at 10 Hz, PWM safe |

Gate for every row: build exit 0, host tests exit 0, and the row's
verification captured.

---

## 5. Resource budget

| Resource | Budget | Basis |
|---|---|---|
| I2C bus | 400 kHz; MPU 14 B ~0.39 ms, mag 6 B ~0.20 ms, BMP 2 B ~0.18 ms | feasibility study §11.2 |
| I2C load at 500 Hz | ~26% of the bus with overhead | feasibility study §11.3 |
| CPU | sensor sampling and CLI < 3% | fixed-point budget plus measured bridge cost |
| RAM | < 2 KB for drivers, buffers and counters | static, no heap |
| Flash | < 20 KB added | current image 220 KiB of 1 MiB app |
| Pins | SDA GPIO20, SCL GPIO19 (header pins), fallback GPIO14/18 | board header, see `docs/crsf_pwm_target_design.md` §2.2 |

BMP180 conversions (4.5-25.5 ms depending on oversampling) run as a state
machine; the bus is never blocked waiting for a conversion.

---

## 6. Failure modes and rollback

| Failure | Behaviour | Rollback |
|---|---|---|
| I2C pins conflict on the board | `i2cscan` finds nothing | change SDA/SCL to free header pins GPIO14/18 per `docs/crsf_pwm_target_design.md` §2.2; HAL and drivers unchanged |
| MPU6050 missing | error counter increments, `sensors` says absent | none; V1 cannot start, so this is a hard stop |
| BMP180 missing | barometer marked absent, sampling continues | altitude features unavailable; V5 degrades |
| Magnetometer missing | marked absent, no error storm | yaw stays gyro-only |
| BMP conversion overruns | sample deadline missed | lower oversampling to oss=0 |
| Console silent | no banner | check `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG`; not a code issue |
| Bridge regression fails | existing behaviour changed | revert the `rc_output` signature change; V0.8 cannot close |

---

## 7. Open questions

| # | Question | Needed by | Default |
|---|---|---|---|
| 1 | GY-87 board pull-ups: are 4.7 kOhm present on SDA/SCL? | V0.2 | assume present; add external if the bus is unreliable |
| 2 | Magnetometer variant on the actual module: QMC5883L or HMC5883L? | V0.5 | ACK probe both addresses |
| 3 | Is the BMP180 `oss=2` conversion (13.5 ms) acceptable at 500 Hz scheduling? | V0.4 | start with oss=0 and raise after measurement |

---

## 8. Build cost

| Item | Value |
|---|---|
| Components | B1, B2, H1-H5, S1-S4, P2, P3, O3 (MANUAL), T1, T2 (16) |
| Layers | L0-L3 (`01-component-plan.md`) |
| Acceptance items | 6 |
| Code | 800-1200 lines including tests |

Cost is counted in components and layers. A layer is accepted on captured
evidence before the next layer is assembled. The build waits only on hardware
availability.
