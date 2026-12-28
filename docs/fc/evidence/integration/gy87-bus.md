# GY-87 auxiliary bus investigation (2026-10-23)

Board: ESP32-C6, `TARGET FC_GY87`, I2C0 on SDA GPIO20 / SCL GPIO19, 400 kHz.
Firmware: `INAV/FC_GY87 0.1.0 built Oct 23 2026`.

Identity note: the identity was later corrected to `INAV`
(`tools/reference/inav-7.1.0-rc1/src/main/build/version.h:21`); the string above shows the current
value.

All captures below are literal serial output. The device sends CRLF line
endings; the code blocks preserve the text with the CRLF characters shown as
line breaks. `^M` was only used in the terminal inspection and is not part of
the stored bytes.

Starting observation, before any driver change:

```
Device  Present  Errors  Age(ms)  Data
IMU     yes          0       1  accel 369 -945 -2168 gyro -58 18 -16
baro    no          24       -  absent
mag     no          24       -  absent
IMU samples: 12405
IMU max gap: 2016 us, frozen: no
```

## Scan with the current firmware

`main/sensors/mpu6050.c` configured `PWR_MGMT_1`, `SMPLRT_DIV`, `CONFIG`,
`GYRO_CONFIG` and `ACCEL_CONFIG` only; it did not write `INT_PIN_CFG (0x37)`.
The `i2cscan` command was the only driver change in this build: it probes
`0x08..0x77` and reads four bytes at register `0x00` from each acknowledging
address.

Raw capture:

```
i2cscan
0x68: FB 79 7E 10
i2cscan: 1 device(s)

# 
```

## Scan with BYPASS_EN

`configure()` then wrote `INT_PIN_CFG = 0x02` (`BYPASS_EN`) after the five
existing writes, and read `0x37` back before and after the write. Boot log:

```
MPU6050 INT_PIN_CFG pre=0x02 post=0x02
```

`pre=0x02` means the MPU6050 had retained `BYPASS_EN` from an earlier run; the
write itself was still issued and verified by the read-back. The accompanying
`USER_CTRL (0x6A)` read returned `0x00` (I2C master disabled) and
`I2C_MST_CTRL (0x24)` returned `0x00`, which are the datasheet conditions for
bypass to take effect.

Raw capture, same firmware state:

```
i2cscan
0x68: FB 79 7E 10
i2cscan: 1 device(s)

# 
```

## Comparison

| Address | Before (no 0x37 write) | After BYPASS_EN (0x37 read back 0x02) |
|---------|------------------------|---------------------------------------|
| 0x68    | ACK, `FB 79 7E 10`     | ACK, `FB 79 7E 10`                    |

No address appeared only after the bypass. Both scans contain exactly one
device, address `0x68`. The bypass hypothesis is refuted for this module on
this bus: enabling `BYPASS_EN` did not make any additional address
acknowledge.

## Supplementary measurements

The two-driver-state comparison above is confounded by `pre=0x02`, so the
register was also driven the other way in a throwaway build:

- `INT_PIN_CFG = 0x00`, read back `pre=0x00 post=0x00`:

  ```
  i2cscan
  0x68: FB 79 7E 10
  i2cscan: 1 device(s)

  # 
  ```

  No difference from the `0x02` state. Both directions of the bypass bit were
  measured, not inferred.

- 100 kHz bus (temporary `TARGET_I2C_HZ` and HAL gate, restored to 400 kHz
  afterwards; no speed change is proposed):

  ```
  i2cscan
  0x68: FB 79 7E 10
  i2cscan: 1 device(s)

  # 
  ```

  The result is unchanged, so a weak or missing pull-up that only matters at
  400 kHz is not the explanation for the host bus.

- `i2cscan` duration measured from the command write to the summary line:
  24.1 ms. The scan is read-only (probe plus `0x00` reads) and does not block
  the 500 Hz sensor task beyond that interval.

- An attempt to probe the auxiliary bus through the MPU6050 I2C master
  (`USER_CTRL` bit 5, `I2C_SLV0_*`, `I2C_MST_STATUS` NACK bit) reported every
  address as acknowledged with `0x00` data, including addresses that do not
  exist on the host bus. That measurement is internally inconsistent and is
  recorded here only as inconclusive; it is not used as evidence.

## sensors after the fix

No new chip ID was observed, so no driver path was added: `bmp180Init()` still
requires `0x77` / id `0x55`, `bmp280`/`bme280` were not added (`0x76`/`0x77`
with id `0x58`/`0x60` were never seen), and the magnetometer still probes
`0x0D` (QMC5883L, id `0xFF`) then `0x1E` (HMC5883L, id `H4 3`).

Detection therefore still fails. Raw `sensors` output after the bypass change:

```
sensors
Device  Present  Errors  Age(ms)  Data
IMU     yes          0       0  accel 369 -942 -2164 gyro -57 19 -15
baro    no          10       -  absent
mag     no          10       -  absent
IMU samples: 5378
IMU max gap: 16615 us, frozen: no

# 
```

Failure reason, stated with the evidence above:

- The host bus is healthy: `0x68` answers and the IMU streams with zero errors.
- `BYPASS_EN` was verified in both directions (`0x00` and `0x02`) with a
  register read-back; neither state exposes another address.
- `USER_CTRL` and `I2C_MST_CTRL` confirm the MPU6050 was not in I2C master
  mode when bypass was enabled.
- 100 kHz produces the same result, so bus timing is not the cause.
- No chip answered at `0x76`, `0x77`, `0x1E`, `0x0D`, or any other address, so
  no new chip ID exists to add to the driver.

What remains is outside what the host bus can observe: the barometer and
magnetometer either are not populated on this module, are not powered, or are
not connected to the MPU6050 auxiliary pins. Those need a physical check
(continuity from the module's XDA/XCL and SDA/SCL pads, supply at each device);
this measurement cannot distinguish them. No success is claimed.
