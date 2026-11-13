/*
 * Single-owner GNSS solution pipeline.
 *
 * Drivers write the driver buffer with gnssSolutionWriteDriver(); the
 * publisher copies it into the published solution, which is the only source
 * consumers read through gnssGetFix().  The timeout state machine runs only in
 * gnssSolutionTick(); consumers never advance it.
 *
 * Units are frozen by docs/fc/02-coordinate-and-units.md and the GNSS 8.0
 * alignment plan section 4.2:
 *   latE7/lonE7   1e-7 degrees
 *   altMm         millimetres
 *   speedCms      centimetres per second
 *   courseCdeg    centidegrees
 *   hdop          x100
 *   ephCm/epvCm   centimetres
 *   velNE/velD    centimetres per second
 *   fixType       0 = no fix, 1 = 2D, 2 = 3D
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "nav/nmea.h"

/* A solution older than this is reported invalid. */
#define GPS_TIMEOUT_MS 1000U

/* iNav gps_private.h:31 GPS_BOOT_DELAY; gps.c:528-536 suppresses SENSOR_GPS. */
#define GNSS_BOOT_DELAY_MS 3000U

typedef struct {
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint16_t millis;
} gnssDateTime_t;

typedef struct {
    uint16_t lastMessageDt;
    uint32_t errors;
    uint32_t timeouts;
    uint32_t packetCount;
} gnssStats_t;

/* Reset precision, counters and validity flags; llh and velocity values stay. */
void gnssSolutionReset(void);

/* Driver entry point: write the unpublished driver buffer. */
void gnssSolutionWriteDriver(const gnssFix_t *fix);

/* Copy driver -> published solution and re-evaluate the validity flags. */
void gnssSolutionPublish(bool timeout);

/* Sole writer of lastMessageMs/lastLastMs (iNav gps.c:219-222). */
void gnssSolutionSetProtocolTimeout(uint32_t nowMs);

/* Provider restart callback invoked after an INITIALIZING delay. */
void gnssSolutionSetRestart(void (*fn)(void));

/* Advance the RUNNING/LOST/INITIALIZING timeout state machine. */
void gnssSolutionTick(void);

/*
 * True when at least one solution has been published and it is still inside
 * the GPS_TIMEOUT window.  This is the iNav SENSOR_GPS equivalent: data was
 * received even when fixType is 0 (no fix yet).
 */
bool gnssSolutionHasCommunication(void);

/* iNav getHwGPSStatus(): 0 none, 1 OK, 2 unavailable; UNHEALTHY is unreachable. */
uint8_t gnssSolutionHwStatus(void);

/* Snapshot of the unpublished driver buffer. */
bool gnssSolutionGetDriver(gnssFix_t *out);

gnssStats_t gnssStatsSnapshot(void);
void gnssStatsError(void);
void gnssStatsPacket(void);
void gnssStatsTimeout(void);
