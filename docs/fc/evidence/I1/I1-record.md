# I1 / typed sensor selection (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

CLI is entered with a leading `#`. `sensors`; then `set acc_hardware = 99`,
reboot, `sensors`; then `set acc_hardware = 1`, `save`, `sensors`.

## Output

Baseline `sensors`:

```text
Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data
IMU     MPU6050    0x68  0x68  ok          yes          0       4  accel ... gyro ...
baro    BMP180     0x77  0x55  ok          yes          0      25  pressure 101574 Pa temp 2990 cC
mag     unknown    -     -     absent      no           0       -  absent
IMU samples: 259
```

`acc_hardware = 99` with a reboot:

```text
IMU unknown - - wrong-id no 0 - not usable
IMU samples: 0
```

`acc_hardware = 1` with `save`: `IMU MPU6050 ... ok` is restored.

## Verdict

(b) met: the unsupported forced type is rejected and visible in the `sensors`
status column (`wrong-id`, 0 samples); restoring the supported type brings the
MPU6050 back. There is no dedicated boot log line for an unsupported forced
type.
