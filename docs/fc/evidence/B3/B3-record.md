# B3 / scheduler flood test (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

CLI is entered with a leading `#`. 20 consecutive `save` cycles, then `tasks`.

## Output

Boot log on a fresh flash (no GPS, no mag):

```text
TARGET: FC_GY87
RESET: usb (11)
FW: INAV/FC_GY87 8.0.0 built Nov  2 2026
gps: autobaud not implemented, using the port baud
hal_pwm: LEDC timer 0: 50 Hz, 14-bit duty
mixer: 0 motor slot(s), 12 entry(ies) not written
gps: UBX parser not implemented
```

`tasks`:

```text
Task                 Rate  Runs      Overruns  Int(us)  CPU%
sensor-bus+attitude   250       525         0      8000  19.6%
control+console       100       361         0      7301  4.2%
housekeeping           10        36         0     99985  0.3%
sched_periodic       stack free: 6004 B  priority: 5
```

20 of 20 `save` cycles acknowledged `Saving`/`Rebooting`. No
`Stack protection fault`, `Guru Meditation` or `panic` appears in any captured
boot log; `Overruns` stayed 0. `tasks` lists no `esp_timer` row.

## Verdict

(b) met: 20/20 saves, zero panics, `Overruns` 0.

Stack high-water: 8192 - 6004 = 2188 B = 26.7 % used, below the 70 % budget.
