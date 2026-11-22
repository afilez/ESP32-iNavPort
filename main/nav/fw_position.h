/*
 * P8 - fixed-wing position/heading controller (roll side).
 *
 * Provenance: iNav 8.0 navigation/navigation_fixedwing.c:394-499
 * (updatePositionHeadingController_FW): heading error, the forced turn
 * direction, the fw_nav PID (bank_fw PID_POS_XY), the 2 Hz error monitor,
 * the 10 Hz-base smoothness PT1 and the bank-angle clamp.  The yaw write is
 * zero while the iNav `nav_use_fw_yaw_control` setting is off (its default).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"

void fwPositionReset(void);

/* iNav navigation_fixedwing.c:228-255 loiterDirection(): +1 right, -1 left.
 * Shared with the navigation layer so the loiter target and the forced turn
 * use one direction source. */
int8_t fwPositionLoiterDirection(void);

/* One position/heading update.  targetHeadingCdeg is the virtual-target
 * bearing and courseCdeg the current ground course.  Returns the roll
 * command in degrees Q16.16 and the yaw-rate command in deg/s Q16.16. */
void fwPositionUpdate(uint32_t dtUs, int32_t targetHeadingCdeg,
                      int32_t courseCdeg, q16_t *rollDeg,
                      q16_t *yawRateDps);
