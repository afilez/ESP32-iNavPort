# H7 / status reports measured values (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

CLI is entered with a leading `#`: `status`.

## Output

```text
System Uptime: 3 seconds
System load: n/a, cycle time: 7235, PID rate: 100, RX rate: 100, System rate: 100
Arming disabled flags:
```

## Verdict

(b) met: the cycle time is the measured `control+console` interval (7235 us).
`System load` is `n/a` because no CPU-load estimator exists.
