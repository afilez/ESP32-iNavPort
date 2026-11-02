# E5 / servo_pwm_rate reaches the HAL (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

CLI is entered with a leading `#`.

1. `set servo_pwm_rate = 330`, `save`, reset.
2. `get servo_pwm_rate`.
3. Restore `servo_pwm_rate = 50`, `save`, reset.

## Output

Boot log after setting 330:

```text
hal_pwm: LEDC timer 0: 330 Hz, 14-bit duty
```

`get servo_pwm_rate`: current value `330`, allowed range `50 - 498`.

Boot log after restoring 50:

```text
hal_pwm: LEDC timer 0: 50 Hz, 14-bit duty
```

## Verdict

(b) met: the configured `servo_pwm_rate` reaches the HAL. LEDC timer 0 runs at
the parameter value (330 Hz), and 50 Hz is restored.
