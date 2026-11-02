# G5 / MSP_ADVANCED_CONFIG (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

MSP v1 host probe, `$M<` framing: `MSP_ADVANCED_CONFIG`.

## Output

```text
MSP_ADVANCED_CONFIG:   len=9   [1,1,1,0,0x80,0x3e,0x32,0,0]
```

Decoded: protocol 0 (STANDARD), motor_pwm_rate 16000, servo_pwm_rate 50.

## Verdict

(b) met: the 9-byte reply is built from the live parameters (protocol, motor
rate, servo rate).
