/*
 * Unit and format constants for the fixed-point flight controller.
 *
 * This is the only file allowed to define pi, 2*pi or a degree/radian
 * constant. Every other module includes this header.
 */
#pragma once

#include <stdint.h>

/* Scale factors. */
#define Q15_ONE 32768L
#define Q16_ONE 65536L
#define Q30_ONE 1073741824L

/* Radian values are Q16.16 with 1 radian = 65536. */
#define RAD_PI 205887L
#define RAD_2PI 411775L
#define RAD_PI_Q30 3373259426LL

/* Angle conversions, Q16.16, rounded once. */
#define DEG_TO_RAD_Q16 1144L
#define RAD_TO_DEG_Q16 3754936L

/* Physical angle resolution. */
#define CDEG_PER_DEG 100L

/*
 * Standard gravity in cm/s^2, Q16.16, used by the fixed-wing coordinated turn
 * (iNav flight/pid.c:997 GRAVITY_CMSS).  iNav uses 980.665f; truncating to
 * 981 cm/s^2 is a 0.03 % difference, inside the turn-rate tolerance.
 */
#define GRAVITY_CMSS_Q16 (981L << 16)

/* Full-scale ranges of the fixed sensor set, compile-time. */
#ifndef GYRO_FS_DPS
#define GYRO_FS_DPS 2000L
#endif
#ifndef ACCEL_FS_G
#define ACCEL_FS_G 16L
#endif
