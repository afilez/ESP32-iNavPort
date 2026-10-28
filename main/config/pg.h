/*
 * P0 parameter-group state and block storage API.
 *
 * The nine PG blocks below are the configuration state that a later storage
 * revision persists.  This stage defines the state instances, the fixed-width
 * wire blobs and the factory reset; it does not touch storage.c, param.c or
 * MSP.
 *
 * Provenance: iNav 6.0 src/main/config/parameter_group.h (PG_DECLARE /
 * PG_DECLARE_ARRAY and the reset hook) and the pg ids in
 * src/main/config/parameter_group_ids.h.  iNav keys blocks by a PG id inside
 * the blob header; here the blob functions are called directly and the caller
 * owns the header (storage v17 in stage B).
 *
 * Every reset starts with memset so struct padding is deterministic and the
 * blob is reproducible.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MAX_PROFILE_COUNT 3

typedef struct {
    uint8_t current_profile_index;
    uint8_t current_battery_profile_index;
    uint8_t current_mixer_profile_index;
} systemConfig_t;

_Static_assert(sizeof(systemConfig_t) == 3,
               "systemConfig_t must match the PG block width table");

extern systemConfig_t systemConfig;

/*
 * Fixed blob sizes.  They are the sum of the array element widths, so they do
 * not depend on TARGET_*: 3 + 400 + 168 + 60 + 132 + 24 + 320 + 128 + 120.
 */
#define SYSTEM_CONFIG_BLOB_SIZE             3u
#define MIXER_PROFILES_BLOB_SIZE            400u
#define PID_PROFILES_BLOB_SIZE              168u
#define CONTROL_RATE_PROFILES_BLOB_SIZE     60u
#define BATTERY_PROFILES_BLOB_SIZE          132u
#define BATTERY_METERS_BLOB_SIZE            24u
#define MODE_CONDITIONS_BLOB_SIZE           320u
#define SERVO_PARAMS_BLOB_SIZE              128u
#define ADJUSTMENT_RANGES_BLOB_SIZE         120u

#define PG_BLOCK_BLOB_SIZE_TOTAL            1355u

/*
 * Payload total above; the storage v17 container adds one 8-byte header per
 * block, so the nine blocks occupy 1355 + 9 * 8 = 1427 bytes on the wire.
 */

/* Wire encoding is memcpy of the padded instance; 0 means "no room". */
size_t systemConfigStorageBlob(uint8_t *out, size_t capacity);
bool systemConfigStorageLoad(const uint8_t *in, size_t length);
void systemConfigReset(void);

size_t mixerProfilesStorageBlob(uint8_t *out, size_t capacity);
bool mixerProfilesStorageLoad(const uint8_t *in, size_t length);
void mixerProfilesReset(void);

size_t pidProfilesStorageBlob(uint8_t *out, size_t capacity);
bool pidProfilesStorageLoad(const uint8_t *in, size_t length);
void pidProfilesReset(void);

size_t controlRateProfilesStorageBlob(uint8_t *out, size_t capacity);
bool controlRateProfilesStorageLoad(const uint8_t *in, size_t length);
void controlRateProfilesReset(void);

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

/* Every block back to factory defaults, in the block order above. */
void pgResetAll(void);
/*
 * Select the PID/rate profile seen by the control service.  Out-of-range
 * indexes are ignored, so a corrupt stored index cannot select a profile that
 * does not exist.
 */
void pgActivateProfile(uint8_t index);
