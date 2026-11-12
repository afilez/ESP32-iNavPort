#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Q15 physical gauss sample, derived from a raw sample by the common layer. */
typedef struct {
    int16_t mx, my, mz;
    uint32_t timestampMs;
} magSample_t;

/* Chip-native raw counts, register order, before axis mapping. */
typedef struct {
    int16_t mx, my, mz;
    uint32_t timestampMs;
} magRawSample_t;

/* iNav normalized body-frame MAG: (raw - zero) * 1024 / gain, int32. */
typedef struct {
    int32_t x, y, z;
    uint32_t timestampMs;
} magNormalizedSample_t;

typedef enum {
    MAG_NONE = 0,
    MAG_QMC5883L,
    MAG_HMC5883L,
    MAG_AK8963,
    MAG_QMC5883P
} magType_t;

/* Central per-type hardware metadata.  lsbPerGauss == 0 means "no scaling"
 * (identity, used by MAG_NONE).  axisMap is the source raw index for output
 * x/y/z; axisSign 0 = positive, 1 = negated. */
typedef struct {
    int32_t lsbPerGauss;
    int8_t axisMap[3];
    uint8_t axisSign[3];
} magMetadata_t;

struct magDev_s;

bool magInit(void);
magType_t magGetType(void);
bool magRead(magSample_t *out);
uint32_t magErrorCount(void);

/* Single source of per-type LSB and axis metadata; NULL for unknown values. */
const magMetadata_t *magTypeMetadata(magType_t type);

/* Mag-specific device reset.  Sets MAG_NONE identity axes, lsbPerGauss 0 and
 * clears the driver callbacks/health.  Does not touch the bus descriptor. */
void magDevReset(struct magDev_s *mag);

/* Copy the type metadata into the device.  Called once by each detector after
 * the type is known. */
void magDevApplyMetadata(struct magDev_s *mag);
