/*
 * P0 parameter-group state and block storage API.
 *
 * The PG blocks below are the configuration state that storage v24 persists
 * (the waypoint mission block lives in nav/mission.c).  This stage defines the
 * state instances, the fixed-width wire blobs and the factory reset; it does
 * not touch storage.c, param.c or MSP.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/config/parameter_group.h (PG_DECLARE /
 * PG_DECLARE_ARRAY and the reset hook) and the pg ids in
 * src/main/config/parameter_group_ids.h.  iNav keys blocks by a PG id inside
 * the blob header; here the blob functions are called directly and the caller
 * owns the header (storage v19 in stage B).
 *
 * Every reset starts with memset so struct padding is deterministic and the
 * blob is reproducible.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "control/motor_mixer.h"
#include "nav/safehome.h"
#include "osd/osd.h"
#include "pwm/timer_override.h"
#include "sensors/rangefinder.h"

#define MAX_PROFILE_COUNT 3

/* iNav 8.0 fc/config.h:30; the array reserves the trailing NUL. */
#define MAX_NAME_LENGTH 16

typedef struct {
    uint8_t current_profile_index;
    uint8_t current_battery_profile_index;
    uint8_t current_mixer_profile_index;
    char craftName[MAX_NAME_LENGTH + 1];
} systemConfig_t;

_Static_assert(sizeof(systemConfig_t) == 20,
               "systemConfig_t must match the PG block width table");

extern systemConfig_t systemConfig;

/*
 * Receiver input map and per-channel range, persisted as PG 44
 * (iNav PG_RX_CHANNEL_RANGE_CONFIG; see pg_registry.c).
 *
 * channelMap is indexed in the canonical AERT order and maps each app-visible
 * position to the 1-based raw receiver slot: channelMap[0] feeds roll,
 * [1] pitch, [2] yaw, [3] throttle, [4..7] aux 1..4.  The factory map is
 * iNav's AETR default: roll/pitch/yaw/throttle <- raw slots 1/2/4/3
 * ({1,2,4,3,5,6,7,8}; iNav 8.0 rx/rx.c:128,173 rcmap = {0,1,3,2}).
 *
 * rxrangeMin/Max calibrate the raw pulse window of channel i onto the canonical
 * 1000..2000 us domain.  The factory values are the identity window.
 *
 * The name is deliberately rxInputConfig_t, not rxConfig_t: main/rx/rx.h owns a
 * resolved runtime struct with the latter name.
 */
#define RX_MAP_COUNT            8u   /* iNav RX_MAP_CHANNELS */
#define RX_RANGE_CHANNEL_COUNT  16u

typedef struct {
    uint8_t  channelMap[RX_MAP_COUNT];
    uint16_t rxrangeMin[RX_RANGE_CHANNEL_COUNT];
    uint16_t rxrangeMax[RX_RANGE_CHANNEL_COUNT];
} rxInputConfig_t;

_Static_assert(sizeof(rxInputConfig_t) == 72u,
               "rxInputConfig_t must match the PG block width table");

extern rxInputConfig_t rxInputConfig;

/*
 * iNav PG_RC_CONTROLS_CONFIG (25), fc/rc_controls.h:104-113.  The four
 * deadbands stay in the block; mid_throttle_deadband is live-bound to the
 * 3d_deadband_throttle C1 parameter, which is the persisted owner.
 * airmodeHandlingType and airmodeThrottleThreshold are projections of the
 * airmode_type and airmode_throttle_threshold parameters; the parameters stay
 * the single owner, and the storage helpers copy them in and out.
 */
typedef struct {
    uint8_t  deadband;
    uint8_t  yaw_deadband;
    uint8_t  pos_hold_deadband;
    uint8_t  alt_hold_deadband;
    uint16_t mid_throttle_deadband;
    uint8_t  airmodeHandlingType;
    uint16_t airmodeThrottleThreshold;
} rcControlsConfig_t;

_Static_assert(sizeof(rcControlsConfig_t) == 10u,
               "rcControlsConfig_t must match the PG block width table");

extern rcControlsConfig_t rcControlsConfig;

/*
 * iNav PG_REVERSIBLE_MOTORS_CONFIG (flight/mixer.h:74-80).  The three C1
 * parameters 3d_deadband_low, 3d_deadband_high and 3d_neutral are live-bound
 * to these fields and persisted through the parameter table; this runtime
 * view adds no PG storage block or STORAGE_VERSION change.
 */
typedef struct {
    uint16_t deadband_low;
    uint16_t deadband_high;
    uint16_t neutral;
} reversibleMotorsConfig_t;

_Static_assert(sizeof(reversibleMotorsConfig_t) == 6u,
               "reversibleMotorsConfig_t must match the iNav PG width");

extern reversibleMotorsConfig_t reversibleMotorsConfig;

/*
 * Storage v19 blocks.  board_alignment (id 2), compass_config (id 40) and
 * gps_config (id 30) duplicate values that also exist as parameters; the
 * parameters are authoritative and the block is only their persisted wire
 * form, synced by the hand-written StorageBlob/StorageLoad pairs in pg.c.
 *
 * compassConfig_t has one byte of internal padding after alignMag (offsets 0,
 * 2, 4, 6).  compassConfigReset() memsets first so that pad byte and the blob
 * are deterministic.
 */
typedef struct {
    int16_t rollDeciDegrees;
    int16_t pitchDeciDegrees;
    int16_t yawDeciDegrees;
} boardAlignment_t;

_Static_assert(sizeof(boardAlignment_t) == 6u,
               "boardAlignment_t must match the PG block width table");

typedef struct {
    uint8_t alignMag;
    int16_t rollDeciDegrees;
    int16_t pitchDeciDegrees;
    int16_t yawDeciDegrees;
} compassConfig_t;

_Static_assert(sizeof(compassConfig_t) == 8u,
               "compassConfig_t must match the PG block width table");

/*
 * iNav 8.0 gpsConfig_t field order (io/gps.h:96-108).  Each field occupies one
 * wire byte; reserved[5] keeps the PG block at 16 bytes.  Field order is blob
 * order, so a block written by the old layout is rejected by the per-PG block
 * version in storage.c instead of being read with shifted offsets.
 */
typedef struct {
    uint8_t provider;
    uint8_t sbasMode;
    uint8_t autoConfig;
    uint8_t autoBaud;
    uint8_t dynModel;
    uint8_t ubloxGalileo;
    uint8_t ubloxBeidou;
    uint8_t ubloxGlonass;
    uint8_t gpsMinSats;
    uint8_t ubloxNavHz;
    uint8_t autoBaudMax;
    uint8_t reserved[5];
} gpsConfig_t;

_Static_assert(sizeof(gpsConfig_t) == 16u,
               "gpsConfig_t must match the PG block width table");

extern motorProfile_t motorProfile;
extern boardAlignment_t boardAlignment;
extern compassConfig_t compassConfig;
extern gpsConfig_t gpsConfig;

/*
 * Fixed blob sizes.  They are the sum of the array element widths, so they do
 * not depend on TARGET_*:
 * 20 + 400 + 1080 + 78 + 132 + 24 + 320 + 128 + 120 + 72
 * + 192 + 6 + 8 + 16 + 10.
 */
#define SYSTEM_CONFIG_BLOB_SIZE             20u
#define MIXER_PROFILES_BLOB_SIZE            400u
#define PID_PROFILES_BLOB_SIZE              1080u
/* v25 and older PG 14 wire width: three 56-byte pre-bank profiles. */
#define CONTROL_RATE_PROFILES_BLOB_SIZE     78u
#define BATTERY_PROFILES_BLOB_SIZE          132u
#define BATTERY_METERS_BLOB_SIZE            24u
#define MODE_CONDITIONS_BLOB_SIZE           320u
#define SERVO_PARAMS_BLOB_SIZE              128u
#define ADJUSTMENT_RANGES_BLOB_SIZE         120u
#define RX_INPUT_CONFIG_BLOB_SIZE            72u
#define MOTOR_MIXER_BLOB_SIZE               192u
#define BOARD_ALIGNMENT_BLOB_SIZE             6u
#define COMPASS_CONFIG_BLOB_SIZE              8u
#define GPS_CONFIG_BLOB_SIZE                 16u
#define RC_CONTROLS_CONFIG_BLOB_SIZE         10u
#define TIMER_OVERRIDES_BLOB_SIZE            TIMER_OUTPUT_OVERRIDE_COUNT

extern uint8_t timerOutputModes[TIMER_OUTPUT_OVERRIDE_COUNT];

/*
 * iNav PG_OSD_LAYOUTS_CONFIG is 1025, which cannot fit the 1-byte wire id, so
 * the layout block is persisted under id 57.  57 is unassigned in iNav 7.1.0-RC1
 * parameter_group_ids.h (the file jumps from 56 to 4095).
 */
#define OSD_LAYOUTS_BLOB_SIZE ((uint16_t)sizeof(osdLayoutsConfig_t))

/*
 * Block widths owned by nav/mission.h and nav/fw_autoland.h.  Those headers
 * are not included here because they pull the math include chain, which not
 * every storage fixture provides; storage.c pins these two macros back to the
 * owning headers with _Static_assert.
 */
#define WAYPOINT_MISSION_STORAGE_BLOB_SIZE  300u
#define FW_APPROACH_STORAGE_BLOB_SIZE       255u

/*
 * Sum of the 20 PG block payload widths.  Every term is a named macro so a
 * width change in an owning header surfaces here as a compile error instead of
 * silently overrunning the container.
 */
#define PG_BLOCK_BLOB_SIZE_TOTAL                                              \
    (SYSTEM_CONFIG_BLOB_SIZE + MIXER_PROFILES_BLOB_SIZE +                     \
     PID_PROFILES_BLOB_SIZE + CONTROL_RATE_PROFILES_BLOB_SIZE +               \
     BATTERY_PROFILES_BLOB_SIZE + BATTERY_METERS_BLOB_SIZE +                  \
     MODE_CONDITIONS_BLOB_SIZE + SERVO_PARAMS_BLOB_SIZE +                     \
     ADJUSTMENT_RANGES_BLOB_SIZE + RX_INPUT_CONFIG_BLOB_SIZE +                \
     MOTOR_MIXER_BLOB_SIZE + BOARD_ALIGNMENT_BLOB_SIZE +                      \
     COMPASS_CONFIG_BLOB_SIZE + GPS_CONFIG_BLOB_SIZE +                        \
     RC_CONTROLS_CONFIG_BLOB_SIZE + OSD_LAYOUTS_BLOB_SIZE +                   \
     WAYPOINT_MISSION_STORAGE_BLOB_SIZE + FW_APPROACH_STORAGE_BLOB_SIZE +     \
     SAFEHOME_BLOB_SIZE + TIMER_OVERRIDES_BLOB_SIZE)

_Static_assert(PG_BLOCK_BLOB_SIZE_TOTAL == 4600u,
               "PG_BLOCK_BLOB_SIZE_TOTAL must match storage.c's frozen size");

/* Wire encoding is memcpy of the padded instance; 0 means "no room". */
size_t timerOverridesStorageBlob(uint8_t *out, size_t capacity);
bool timerOverridesStorageLoad(const uint8_t *in, size_t length);
void timerOverridesReset(void);

uint8_t timerOutputModeConfigGet(uint8_t timer);
bool timerOutputModeConfigSet(uint8_t timer, uint8_t mode);

size_t systemConfigStorageBlob(uint8_t *out, size_t capacity);
bool systemConfigStorageLoad(const uint8_t *in, size_t length);
void systemConfigReset(void);

size_t mixerProfilesStorageBlob(uint8_t *out, size_t capacity);
bool mixerProfilesStorageLoad(const uint8_t *in, size_t length);
void mixerProfilesReset(void);

size_t pidProfilesStorageBlob(uint8_t *out, size_t capacity);
bool pidProfilesStorageLoad(const uint8_t *in, size_t length);
void pidProfilesReset(void);
void pidProfilesSyncControllerTypeFromParam(void);
void pidProfilesControllerTypeStoreToParam(void);
void pidProfilesSyncLimitsFromParams(void);
void pidProfilesLimitsStoreToParam(void);
void pidProfilesSyncGainsFromParams(void);
void pidProfilesGainsStoreToParam(void);

size_t controlRateProfilesStorageBlob(uint8_t *out, size_t capacity);
bool controlRateProfilesStorageLoad(const uint8_t *in, size_t length);
void controlRateProfilesReset(void);

/* Reset only one PID profile to the compiled defaults (MSP_SET_RESET_CURR_PID,
 * iNav PG_RESET_CURRENT(pidProfile)). */
void pidProfileResetActive(uint8_t index);

/* v16 -> v17 migration only: carry the persisted MSP_RC_TUNING scalars into
 * profile 0.  Never call this on a factory-default device, where the iNav
 * defaults (rc_expo 70, rc_yaw_expo 20) must win. */
void controlRateProfilesImportLegacy(void);

size_t batteryProfilesStorageBlob(uint8_t *out, size_t capacity);
bool batteryProfilesStorageLoad(const uint8_t *in, size_t length);
void batteryProfilesReset(void);

size_t batteryMetersStorageBlob(uint8_t *out, size_t capacity);
bool batteryMetersStorageLoad(const uint8_t *in, size_t length);
void batteryMetersReset(void);

size_t modeConditionsStorageBlob(uint8_t *out, size_t capacity);
bool modeConditionsStorageLoad(const uint8_t *in, size_t length);
void modeConditionsReset(void);

size_t servoParamsStorageBlob(uint8_t *out, size_t capacity);
bool servoParamsStorageLoad(const uint8_t *in, size_t length);
void servoParamsReset(void);

size_t adjustmentRangesStorageBlob(uint8_t *out, size_t capacity);
bool adjustmentRangesStorageLoad(const uint8_t *in, size_t length);
void adjustmentRangesReset(void);

size_t rxInputConfigStorageBlob(uint8_t *out, size_t capacity);
bool rxInputConfigStorageLoad(const uint8_t *in, size_t length);
void rxInputConfigReset(void);
const rxInputConfig_t *rxInputConfigGet(void);

size_t motorProfileStorageBlob(uint8_t *out, size_t capacity);
bool motorProfileStorageLoad(const uint8_t *in, size_t length);
void motorProfileReset(void);

size_t boardAlignmentStorageBlob(uint8_t *out, size_t capacity);
bool boardAlignmentStorageLoad(const uint8_t *in, size_t length);
void boardAlignmentReset(void);

size_t compassConfigStorageBlob(uint8_t *out, size_t capacity);
bool compassConfigStorageLoad(const uint8_t *in, size_t length);
void compassConfigReset(void);

size_t gpsConfigStorageBlob(uint8_t *out, size_t capacity);
bool gpsConfigStorageLoad(const uint8_t *in, size_t length);
void gpsConfigReset(void);
void gpsConfigResetToDefaults(void);
/*
 * Bind the live gpsConfig fields to their C1 parameter rows.  Idempotent per
 * param table generation; GNSS consumers call this at init/reset and before
 * periodic reads.  Defined in nav/gnss_solution.c so host targets that do not
 * link pg.c still resolve it; pgResetAll() binds the same fields through
 * gpsConfigReset().
 */
void gpsConfigEnsureBound(void);

size_t rcControlsConfigStorageBlob(uint8_t *out, size_t capacity);
bool rcControlsConfigStorageLoad(const uint8_t *in, size_t length);
void rcControlsConfigReset(void);

/* iNav PG_RANGEFINDER_CONFIG (parameter_group_ids.h:96), reset from the C1
 * parameters rangefinder_hardware and rangefinder_median_filter. */
void rangefinderConfigReset(void);

size_t osdLayoutsStorageBlob(uint8_t *out, size_t capacity);
bool osdLayoutsStorageLoad(const uint8_t *in, size_t length);
void osdLayoutsReset(void);

/* Every block back to factory defaults, in the block order above. */
void pgResetAll(void);
/*
 * Select the PID/rate profile seen by the control service.  Out-of-range
 * indexes are ignored, so a corrupt stored index cannot select a profile that
 * does not exist.
 */
void pgActivateProfile(uint8_t index);
