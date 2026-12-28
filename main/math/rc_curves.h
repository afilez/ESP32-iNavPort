/*
 * RC stick curves, ported from iNav 7.1.0-RC1.
 *
 * Provenance:
 *   rcLookup              tools/reference/inav-7.1.0-rc1/src/main/fc/rc_curves.c:56
 *   getAxisRcCommand      tools/reference/inav-7.1.0-rc1/src/main/fc/fc_core.c:179-196
 *   applyDeadbandRescaled tools/reference/inav-7.1.0-rc1/src/main/common/maths.c:147
 *   scaleRange            tools/reference/inav-7.1.0-rc1/src/main/common/maths.c:213
 *   scaleRangef           tools/reference/inav-7.1.0-rc1/src/main/common/maths.c:220
 *
 * rcLookup is iNav's float/lrintf curve re-expressed in exact integer
 * arithmetic, including its round-half-to-even tie rule, so the ported code
 * reproduces iNav's output bit for bit without a soft-float call on the flight
 * path. getAxisRcCommand turns a 1000..2000 us channel into the +-500 stick
 * command the control law consumes.
 *
 * scaleRangef is iNav's float helper in Q16 form: this tree forbids float and
 * double outside host tests (tools/check_fixed.sh), so the same linear map runs
 * on q16_t and truncates its intermediate division toward zero.
 */
#pragma once

#include <stdint.h>

#include "fixed.h"

/*
 * iNav's expo curve. x is the stick deflection in +-500, expo8 is 0..100.
 * The endpoints and the centre are fixed points for every expo value:
 * rcLookup(0, e) == 0 and rcLookup(+-500, e) == +-500.
 */
int16_t rcLookup(int32_t x, uint8_t expo8);

/*
 * Remove a deadband and rescale the remaining travel back onto [min, max].
 * A value inside the deadband reads as zero; a zero deadband is the identity.
 */
int32_t applyDeadbandRescaled(int32_t value, int32_t deadband, int32_t min,
                              int32_t max);

/* Linear map srcMin..srcMax -> dstMin..dstMax, truncating toward zero. */
int32_t scaleRange(int32_t x, int32_t srcMin, int32_t srcMax, int32_t dstMin,
                   int32_t dstMax);

/* Q16 form of iNav's float scaleRangef(): same map, integer arithmetic. */
q16_t scaleRangef(q16_t x, q16_t srcMin, q16_t srcMax, q16_t dstMin,
                  q16_t dstMax);

/*
 * One RC channel -> one stick command, iNav's fc_core.c order:
 * constrain(raw - 1500, -500, 500), rescale around the deadband, expo curve.
 */
int16_t getAxisRcCommand(int16_t raw, int16_t expo8, int16_t deadband);
