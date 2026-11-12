/*
 * FAKE GNSS provider injection.
 *
 * Reference: iNav 8.0 src/main/io/gps_fake.c:53-97.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "nav/gnss_solution.h"

/*
 * Write one synthetic solution and publish it.  There is no CLI or parameter
 * switch; the caller owns the provider selection.
 */
void gpsFakeSet(uint8_t fixType, uint8_t numSat, int32_t latE7, int32_t lonE7,
                int32_t altMm, int16_t speedCms, int16_t courseCdeg,
                int16_t velN, int16_t velE, int16_t velD,
                const gnssDateTime_t *time);
