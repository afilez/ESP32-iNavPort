> Historical record. Superseded; not a current source.

# V5 — Navigation

Status: draft for approval
Parent: `docs/fc_development_scheme.md` §6 V5 (program scheme)
Predecessor: V4 (control output)
Successor: none

This is the implementation-level scheme for V5. It fixes the GNSS input, the
local position frame, the waypoint math, the navigation state machine and the
altitude-hold contract.

---

## 1. Goal and runnable increment

At the end of V5 the aircraft:

- reads GNSS on UART1 at 9600 8N1 (NMEA 0183), with u-blox auto-configuration
  when the module supports it,
- maintains a local position and velocity,
- flies a waypoint list and returns to home,
- holds barometric altitude,
- degrades predictably on GNSS loss.

Runnable increment: in SIL, fly a four-waypoint mission and an RTH; on the
bench, feed recorded NMEA and watch the navigation state machine follow the
same sequence.

---

## 2. Scope boundary

### 2.1 In scope

| Area | Included |
|---|---|
| GNSS input | NMEA 0183 GGA/RMC/VTG parser, checksum validation |
| UBX | version poll, CFG-PRT, CFG-RATE, CFG-NAV5, CFG-MSG, NAK fallback |
| Position | int32 centimetre local frame, Q16.16 velocity |
| Waypoints | fixed capacity list, bearing, distance, cross-track |
| Navigation | MANUAL, WP, RTH, LOITER state machine |
| Altitude | BMP180-based hold with climb-rate command |
| Persistence | navigation parameters in the V2 table |
| Tests | parser, waypoint math, FSM, SIL mission and RTH |

### 2.2 Out of scope

| Excluded | Reason |
|---|---|
| Mission upload over MSP | waypoint list is set from the console |
| Geofence | not required by the definition of done |
| Terrain following | no terrain data |
| Automatic landing | out of scope for the first version |
| Magnetic heading fusion | optional; GNSS course is the primary source |

---

## 3. Interface contracts

### 3.1 GNSS (`main/nav/gnss.h`)

```c
typedef struct {
    int32_t latE7;        /* degrees x 1e7 */
    int32_t lonE7;
    int32_t altMm;
    int32_t speedCms;
    int32_t courseCdeg;   /* 0..35999 */
    uint8_t fixType;      /* 0 none, 2 2D, 3 3D */
    uint8_t satellites;
    uint16_t hdop;        /* 0.01 units */
    uint32_t timestampMs;
    bool valid;
} gnssFix_t;

bool gnssInit(void);
void gnssProcess(void);                 /* 10 Hz housekeeping */
bool gnssGetFix(gnssFix_t *out);
```

Rules:

- Default UART format: 9600 8N1.
- Parser accepts GGA, RMC and VTG; other sentences are ignored.
- A sentence with a bad checksum is dropped and counted.
- A fix older than 2 s is reported as `valid = false`.

### 3.2 UBX auto-configuration (`main/nav/gnss_ubx.h`)

```c
bool gnssUbxStart(void);
void gnssUbxProcess(void);
bool gnssUbxIsConfigured(void);
```

Sequence:

1. poll version,
2. `CFG-PRT` (keep 9600, 8N1),
3. `CFG-RATE` (5 Hz),
4. `CFG-NAV5` (airborne 2g),
5. `CFG-MSG` (NAV-PVT on, NMEA off).

Rules:

- Any NAK aborts the sequence and returns to NMEA parsing without a reboot.
- The sequence runs once per boot and is skipped when the module is not
  u-blox.
- Behaviour is informed by iNav `src/main/io/gps_ublox.c` (`gpsConfigure`);
  no code is copied.

### 3.3 Position (`main/nav/position.h`)

```c
typedef struct {
    int32_t northCm;
    int32_t eastCm;
    q16_t   vNorth;       /* m/s, Q16.16 */
    q16_t   vEast;
    uint32_t timestampMs;
    bool valid;
} position_t;

void positionInit(const gnssFix_t *origin);
void positionUpdate(const gnssFix_t *fix);
const position_t *positionGet(void);
void positionSetOrigin(const gnssFix_t *origin);
```

Rules:

- The origin is the first valid fix after boot or after `navSetHome`.
- Distances are int32 centimetres; squared distances use int64.
- The local frame is a tangent plane; the geodetic conversion is done once per
  fix, not per waypoint.

### 3.4 Waypoints (`main/nav/waypoint.h`)

```c
#define NAV_MAX_WAYPOINTS 16

typedef struct {
    int32_t latE7;
    int32_t lonE7;
    int32_t altMm;
} waypoint_t;

int32_t waypointBearingCdeg(const gnssFix_t *from, const waypoint_t *to);
int32_t waypointDistanceCm(const gnssFix_t *from, const waypoint_t *to);
int32_t waypointCrossTrackCm(const position_t *pos, const waypoint_t *from,
                             const waypoint_t *to);
bool waypointReached(const position_t *pos, const waypoint_t *wp,
                     uint16_t radiusM);
```

### 3.5 Navigation (`main/nav/nav.h`)

```c
typedef enum {
    NAV_MANUAL,
    NAV_WP,
    NAV_RTH,
    NAV_LOITER
} navState_t;

bool navInit(void);
bool navSetMode(navState_t mode);
navState_t navGetMode(void);
void navUpdate(const gnssFix_t *fix, const attitudeSnapshot_t *att,
               const baroSample_t *baro, controlSetpoint_t *out);
```

Rules:

- `navUpdate` fills a `controlSetpoint_t`; it never writes PWM.
- WP mode advances when `waypointReached` is true; the last waypoint switches
  to LOITER.
- RTH targets the stored home position; arrival switches to LOITER.
- GNSS loss for more than 1 s exits WP into RTH-hold, then LOITER after the
  configured timeout.
- Low-speed course is unreliable; below 3 m/s, bearing to the target is used
  instead of course over ground.

### 3.6 Altitude hold (`main/nav/altitude.h`)

```c
typedef struct {
    int32_t targetAltMm;
    q16_t   climbCmd;     /* m/s, Q16.16 */
} altitudeHold_t;

void altitudeInit(altitudeHold_t *a, int32_t targetAltMm);
void altitudeUpdate(altitudeHold_t *a, const baroSample_t *baro,
                    q16_t *throttleOut);
```

Rules:

- A first-order loop on altitude error produces a climb command, clamped to
  +-3 m/s.
- A barometer timeout degrades to zero climb; it never changes attitude.
- Altitude is relative to the home barometric reading, not to sea level.

---

## 4. Work breakdown

| ID | Change | Files | Verification |
|---|---|---|---|
| V5.1 | NMEA parser | `main/nav/gnss.c/.h`, `test/spec/test_gnss.c` | GGA/RMC/VTG, bad checksum, 30 min at 5 Hz |
| V5.2 | UBX auto-config | `main/nav/gnss_ubx.c/.h` | ACKs, NAV-PVT at 5 Hz, NAK falls back |
| V5.3 | Position and velocity | `main/nav/position.c/.h`, `test/spec/test_position.c` | 1 km track within 2 m |
| V5.4 | Waypoint math | `main/nav/waypoint.c/.h`, `test/spec/test_waypoint.c` | known geodesic distances |
| V5.5 | Navigation FSM | `main/nav/nav.c/.h`, `test/spec/test_nav.c` | every transition and timeout |
| V5.6 | Altitude hold | `main/nav/altitude.c/.h`, `test/spec/test_altitude.c` | +-5 m in SIL; baro timeout degrades |
| V5.7 | SIL mission and RTH | `test/sil/nav_mission.c`, `test/sil/nav_rth.c` | cross-track < 10 m, RTH < 15 m |
| V5.8 | Flight mission and RTH | none | waypoint mission and RTH completed |

Gate for every row: build exit 0, host tests exit 0, and the row's
verification captured.

---

## 5. Resource budget

| Resource | Budget | Basis |
|---|---|---|
| CPU at 10 Hz | < 2% | navigation is small compared with attitude |
| RAM | < 4 KB (fix, position, waypoints, FSM) | 16 waypoints x 12 bytes |
| Flash | < 20 KB added | parser, UBX tables, navigation |
| UART | 9600 8N1, < 10% duty at 5 Hz | NMEA sentence length |
| GNSS latency | < 200 ms from sentence to fix | 5 Hz input |

The navigation task runs at 10 Hz and must never block on UART; `gnssProcess`
drains the RX buffer and returns.

---

## 6. Failure modes and rollback

| Failure | Behaviour | Rollback |
|---|---|---|
| NMEA checksum errors | sentence dropped, counter increments | check baud rate and wiring |
| UBX NAK | fall back to NMEA, no reboot | leave the module in NMEA mode |
| GNSS loss in WP | RTH-hold within 1 s, then LOITER | reacquire and resume manually |
| Position drift | waypoint error grows | reset origin with `navSetHome` |
| Barometer timeout | altitude hold degrades to zero climb | disable altitude hold by parameter |
| Low-speed course noise | bearing used below 3 m/s | none |
| Waypoint list empty | WP mode rejected | add a waypoint first |

---

## 7. Open questions

| # | Question | Needed by | Default |
|---|---|---|---|
| 1 | GNSS module model and whether it is u-blox | V5.2 | NMEA 9600; UBX only if the version poll answers |
| 2 | Waypoint radius | V5.5 | 15 m |
| 3 | RTH loiter radius and timeout | V5.5 | 50 m radius, 30 s timeout |
| 4 | Altitude-hold gains | V5.6 | conservative, tuned in SIL |

---

## 8. Build cost

| Item | Value |
|---|---|
| Components | N1-N6, P4 (7) |
| Layers | L-1 .. L4 |
| Acceptance items | 8 |
| Code | 1500-2200 lines including tests and SIL |

Cost is counted in components and layers. N1, N3 and N4 are accepted on the
host in L1; N2, N5 and N6 need the GNSS stream and the control service, so
they are accepted in L2-L4. Flight test is the only part that waits on the
airframe.
