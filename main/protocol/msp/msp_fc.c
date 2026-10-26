/*
 * MSP Flight Controller Command Handler
 *
 * Fills response payloads for the iNav Configurator command set.
 * Framing and CRC are the caller's job (msp_protocol.c).
 *
 * One command table drives both the reply-length check and the payload writer,
 * so a new command is registered in exactly one place.
 *
 * Contract: docs/fc/components/p1-msp-fc.md
 */

#include "msp_fc.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "config/param.h"
#include "config/pg_registry.h"
#include "config/port_config.h"
#include "fc/rc_modes.h"
#include "msp_sensor.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "platform.h"
#include "target_config.h"

/*
 * Navigation sources are referenced weakly on purpose: the MSP handler also
 * links into test binaries that do not pull in nav/nmea.c or nav/position.c,
 * and a missing symbol then reads as NULL instead of failing the link. The
 * firmware links both modules, so the production build always resolves them.
 */
__attribute__((weak)) bool gnssGetFix(gnssFix_t *out);
__attribute__((weak)) const position_t *positionGet(void);

/* Commands answered by this component (iNav MSP v1 set). */
#define MSP_FC_API_VERSION   1
#define MSP_FC_VARIANT       2
#define MSP_FC_VERSION       3
#define MSP_FC_BOARD_INFO    4
#define MSP_FC_BUILD_INFO    5
#define MSP_FC_MODE_RANGES    34
#define MSP_FC_SET_MODE_RANGE 35
#define MSP_FC_MIXER         42
#define MSP_FC_STATUS        101
#define MSP_FC_RAW_IMU       102
#define MSP_FC_SERVO         103
#define MSP_FC_MOTOR         104
#define MSP_FC_RC            105
#define MSP_FC_ATTITUDE      108
#define MSP_FC_ANALOG        110
#define MSP_FC_BOXNAMES      116
#define MSP_FC_BOXIDS        119
#define MSP_FC_UID           160
#define MSP_FC_EEPROM_WRITE  250
#define MSP2_PID             0x2030
#define MSP2_PID_TERM_COUNT  4

/* Payload sizes, each verified against the iNav handler named at the writer. */
#define MSP_FC_INAV_ANALOG_SIZE          24
#define MSP_FC_AIR_SPEED_SIZE             4
#define MSP_FC_RX_CONFIG_SIZE            24
#define MSP_FC_INAV_MISC_SIZE            41
#define MSP_FC_INAV_MISC2_SIZE           10
#define MSP_FC_INAV_BATTERY_CONFIG_SIZE  29
#define MSP_FC_ARMING_CONFIG_SIZE         2
#define MSP_FC_BOARD_ALIGNMENT_SIZE       6
#define MSP_FC_SENSOR_ALIGNMENT_SIZE      4
#define MSP_FC_ADVANCED_CONFIG_SIZE       9
#define MSP_FC_VTX_CONFIG_SIZE            1
#define MSP_FC_CURRENT_METER_CONFIG_SIZE  7
#define MSP_FC_SENSOR_CONFIG_SIZE         6
#define MSP_FC_RATE_PROFILE_SIZE         15
#define MSP_FC_SAFEHOME_SIZE             10
#define MSP_FC_ALTITUDE_SIZE             10
#define MSP_FC_RAW_GPS_SIZE              18
#define MSP_FC_COMP_GPS_SIZE              5
#define MSP_FC_SENSOR_STATUS_SIZE         9
#define MSP_FC_ACTIVEBOXES_SIZE           4
#define MSP_FC_INAV_STATUS_SIZE          18

#if defined(TARGET_PWM_CHANNELS)
#define MSP_FC_OUTPUT_MAPPING_COUNT TARGET_PWM_CHANNELS
#else
#define MSP_FC_OUTPUT_MAPPING_COUNT 0
#endif

#if defined(TARGET_PWM_FREQ_HZ)
#define MSP_FC_SERVO_PWM_RATE TARGET_PWM_FREQ_HZ
#else
#define MSP_FC_SERVO_PWM_RATE 0
#endif

/* iNav rxSerialReceiverType_e (iNav/6.0/src/main/rx/rx.h:70-83). */
#define MSP_FC_SERIALRX_SBUS  2
#define MSP_FC_SERIALRX_IBUS  4
#define MSP_FC_SERIALRX_CRSF  6

/* iNav rxReceiverType_e (iNav/6.0/src/main/rx/rx.h:58-63). */
#define MSP_FC_RX_TYPE_SERIAL 1
#define MSP_FC_RX_TYPE_SIM    3

/* iNav stick-check defaults (iNav/6.0/src/main/fc/settings.yaml:617-626). */
#define MSP_FC_MIN_CHECK_US   1100
#define MSP_FC_MAX_CHECK_US   1900

/* iNav pulse limits (iNav/6.0/src/main/rx/rx.h:34-35). */
#define MSP_FC_RX_PULSE_MIN_US 750
#define MSP_FC_RX_PULSE_MAX_US 2250

/* iNav pulse range (iNav/6.0/src/main/rx/rx.h:30-31). */
#define MSP_FC_PULSE_RANGE_MIN_US 1000
#define MSP_FC_PULSE_RANGE_MAX_US 2000

/*
 * iNav sensor hardware ids: ACC_AUTODETECT (sensors/acceleration.h:36-37),
 * BARO_AUTODETECT (sensors/barometer.h:25-26), MAG_AUTODETECT
 * (sensors/compass.h:31-32), PITOT_MSP (sensors/pitotmeter.h:33).
 */
#define MSP_FC_ACC_AUTODETECT 1
#define MSP_FC_BARO_AUTODETECT 1
#define MSP_FC_MAG_AUTODETECT 1
#define MSP_FC_PITOT_MSP      6
#define MSP_FC_SENSOR_NONE    0

/* iNav TIM_USE_SERVO (iNav/6.0/src/main/drivers/timer.h:118). */
#define MSP_FC_TIM_USE_SERVO 0x08

/* iNav MAX_SAFE_HOMES (iNav/6.0/src/main/navigation/navigation.h:47). */
#define MSP_FC_MAX_SAFE_HOMES 8

/* iNav battery enums (iNav/6.0/src/main/sensors/battery_config_structs.h:35-45). */
#define MSP_FC_BAT_VOLTAGE_RAW     0
#define MSP_FC_BAT_VOLTAGE_SAG_COMP 1
#define MSP_FC_BAT_CAPACITY_MAH    0
#define MSP_FC_BAT_CAPACITY_MWH    1

/* iNav MAX_SUPPORTED_RC_CHANNEL_COUNT without USE_24CHANNELS (rx/rx.h:88). */
#define MSP_FC_MAX_RC_CHANNEL_COUNT 18

/* iNav gpsProvider_e (iNav/6.0/src/main/io/gps.h:36-41). */
#define MSP_FC_GPS_PROVIDER_NMEA 4

#define MSP_FC_STATUS_CYCLE_TIME 2000
#define MSP_FC_SENSOR_IMU        0x0001
#define MSP_FC_STATUS_PROFILE    0
#define MSP_FC_ANALOG_MAX_VBAT   255
#define MSP_FC_RC_MIN_US         1000
#define MSP_FC_RC_MAX_US         2000
#define MSP_FC_MIXER_CUSTOM_AIRPLANE 24

#define MSP_FC_API_PROTOCOL  0
#define MSP_FC_API_MAJOR     2
#define MSP_FC_API_MINOR     5
#define MSP_FC_VERSION_MAJOR 8
#define MSP_FC_VERSION_MINOR 0
#define MSP_FC_VERSION_PATCH 0
#define MSP_FC_HW_REVISION   1

/*
 * Feature bits. Values come from iNav's feature flag enum
 * (iNav/6.0/src/main/fc/config.h:50,56,68); MSP_FEATURE itself reports a
 * single uint32 mask (iNav/6.0/src/main/fc/fc_msp.c:974).
 */
#define MSP_FC_FEATURE_TELEMETRY  (1u << 10)
#define MSP_FC_FEATURE_LED_STRIP  (1u << 16)
#define MSP_FC_FEATURE_PWM_OUTPUT (1u << 28)

/*
 * iNav setting type codes (iNav/6.0/src/main/fc/settings.h:22-30). Section and
 * mode are separate bytes in MSP2_COMMON_SETTING_INFO
 * (iNav/6.0/src/main/fc/fc_msp.c:3437-3441).
 */
#define MSP_SETTING_TYPE_U8     0
#define MSP_SETTING_TYPE_U16    2
#define MSP_SETTING_TYPE_U32    4
#define MSP_SETTING_SECTION_MASTER 0
#define MSP_SETTING_MODE_DIRECT    0

/*
 * Mixer parameters are the servo source. 9 outputs exist as mix_0..mix_8
 * (main/config/param_defaults.c); the mapping below is local because iNav's
 * servo params (min/max/middle/rate) and this firmware's mixer slots
 * (src/rate/offset/reverse/neutral) are different models.
 */
#define MSP_FC_SERVO_CONFIG_COUNT 9
#define MSP_FC_SERVO_CONFIG_SIZE  14
#define MSP_FC_SERVO_RATE_FULL    100
#define MSP_FC_SERVO_FORWARD_UNUSED 255
#define MSP_FC_SERVO_TRAVEL_MAX_US  2000
#define MSP_FC_MIXER_PLATFORM_AIRPLANE 1
#define MSP_FC_INAV_MIXER_SIZE 9
#define MSP_FC_STATUS_EX_SIZE 16
#define MSP_FC_NAME_SIZE 1
#define MSP_FC_DATAFLASH_SUMMARY_SIZE 13

/* MSP_BOARD_INFO fields before the target name: identifier(4) +
 * hardwareRevision(2) + osdUsed(1) + commCapabilities(1) + nameLength(1).
 * The target name itself is TARGET_NAME without its NUL. */
#define MSP_FC_BOARD_INFO_BASE_SIZE 9

/* iNav/7.1/src/main/build/version.h:28-34: BUILD_DATE_LENGTH 11 +
 * BUILD_TIME_LENGTH 8 + GIT_SHORT_REVISION_LENGTH 8. */
#define MSP_FC_BUILD_HASH_SIZE  8
#define MSP_FC_BUILD_INFO_SIZE  27

/* iNav MAX_NAME_LENGTH (iNav 7.1.0-RC1 src/main/fc/config.h:30). */
#define MSP_FC_MAX_NAME_LENGTH 16

#define MSP_FC_SIZE_DYNAMIC (-1)

/* iNav family identifier; Configurator keys on these four bytes
 * (iNav/6.0/src/main/build/version.h:21, FC_FIRMWARE_NAME). */
static const char s_fcVariant[4] = {'I', 'N', 'A', 'V'};
static const char s_boardName[4] = {'G', 'Y', '8', '7'};
static const char s_buildDate[11] = "Oct 22 2026";
static const char s_buildTime[8] = "15:00:00";
static const char s_buildHash[MSP_FC_BUILD_HASH_SIZE] = "local000";

static int32_t s_lastRollCdeg;
static int32_t s_lastPitchCdeg;
static int32_t s_lastYawCdeg;

__attribute__((weak)) bool mspFcSnapshotImu(imuSample_t *out)
{
    (void)out;
    return false;
}

__attribute__((weak)) bool mspFcSnapshotAttitude(int32_t *rollCdeg,
                                                 int32_t *pitchCdeg,
                                                 int32_t *yawCdeg,
                                                 bool *valid)
{
    (void)rollCdeg;
    (void)pitchCdeg;
    (void)yawCdeg;
    (void)valid;
    return false;
}

__attribute__((weak)) uint8_t mspFcSnapshotRc(uint16_t *us, uint8_t *rssi)
{
    (void)us;
    (void)rssi;
    return 0;
}

__attribute__((weak)) uint8_t mspFcSnapshotServo(uint16_t *pulseUs)
{
    (void)pulseUs;
    return 0;
}

__attribute__((weak)) uint32_t mspFcSnapshotStatusFlags(void)
{
    return 0;
}

__attribute__((weak)) bool mspFcSnapshotSensorHealth(mspFcSensorHealth_t *out)
{
    (void)out;
    return false;
}

__attribute__((weak)) uint16_t mspFcSnapshotCycleTimeUs(void)
{
    return 0;
}

__attribute__((weak)) uint32_t mspFcSnapshotActiveBoxes(void)
{
    return 0;
}

__attribute__((weak)) uint32_t mspFcSnapshotArmingFlags(void)
{
    return 0;
}

__attribute__((weak)) bool mspFcSnapshotAnalog(mspFcAnalog_t *out)
{
    (void)out;
    return false;
}

__attribute__((weak)) bool mspFcSnapshotUid(uint32_t uid[3])
{
    (void)uid;
    return false;
}

__attribute__((weak)) uint8_t mspFcSnapshotMotors(uint16_t *pulseUs)
{
    (void)pulseUs;
    return 0;
}

/* Persistence hook. The weak default is a safe no-op: targets or tests
 * without a storage backend ACK the command without writing anything.
 * The FC build overrides this with storageSave(). */
__attribute__((weak)) bool mspFcSaveConfig(void)
{
    return true;
}

static void putU16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFF);
    dst[1] = (uint8_t)((value >> 8) & 0xFF);
}

static void putU32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFF);
    dst[1] = (uint8_t)((value >> 8) & 0xFF);
    dst[2] = (uint8_t)((value >> 16) & 0xFF);
    dst[3] = (uint8_t)((value >> 24) & 0xFF);
}

static uint16_t readU16(const uint8_t *src)
{
    return (uint16_t)(src[0] | (src[1] << 8));
}

static uint32_t readU32(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}

static void putI16(uint8_t *dst, int32_t value)
{
    if (value > INT16_MAX) {
        value = INT16_MAX;
    } else if (value < INT16_MIN) {
        value = INT16_MIN;
    }
    putU16(dst, (uint16_t)(int16_t)value);
}

static uint8_t servoCount(void)
{
    uint16_t pulses[MSP_FC_MAX_SERVO_CHANNELS];
    uint8_t count = mspFcSnapshotServo(pulses);

    return count > MSP_FC_MAX_SERVO_CHANNELS ? MSP_FC_MAX_SERVO_CHANNELS
                                             : count;
}

static int boxNamesLength(void)
{
    int length = 0;

    for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {
        length += (int)strlen(rcModesBoxName((boxId_e)i)) + 1;
    }
    return length;
}

static void writeApiVersion(uint8_t *reply)
{
    reply[0] = MSP_FC_API_PROTOCOL;
    reply[1] = MSP_FC_API_MAJOR;
    reply[2] = MSP_FC_API_MINOR;
}

static void writeVariant(uint8_t *reply)
{
    memcpy(reply, s_fcVariant, sizeof(s_fcVariant));
}

static void writeFcVersion(uint8_t *reply)
{
    reply[0] = MSP_FC_VERSION_MAJOR;
    reply[1] = MSP_FC_VERSION_MINOR;
    reply[2] = MSP_FC_VERSION_PATCH;
}

static int boardInfoLength(void)
{
    return MSP_FC_BOARD_INFO_BASE_SIZE + (int)(sizeof(TARGET_NAME) - 1);
}

static void writeBoardInfo(uint8_t *reply)
{
    /* iNav/7.1/src/main/fc/fc_msp.c:368 (the checkout is the iNav/6.0
     * directory) streams boardIdentifier, hardwareRevision, osdUsed,
     * commCapabilities, targetNameLength and targetName. Configurator 8.0.1
     * reads the trailing fields for any firmware newer than 4.1.0, so a short
     * reply aborts its connect chain. */
    memcpy(reply, s_boardName, sizeof(s_boardName));
    putU16(&reply[4], MSP_FC_HW_REVISION);
    reply[6] = 0;    /* osdUsed: no OSD hardware on this board */
    reply[7] = 0x01; /* commCapabilities: VCP (USB Serial/JTAG), no softserial */
    reply[8] = (uint8_t)(sizeof(TARGET_NAME) - 1);
    memcpy(&reply[MSP_FC_BOARD_INFO_BASE_SIZE], TARGET_NAME,
           sizeof(TARGET_NAME) - 1);
}

static void writeBuildInfo(uint8_t *reply)
{
    memcpy(reply, s_buildDate, sizeof(s_buildDate));
    memcpy(&reply[11], s_buildTime, sizeof(s_buildTime));
    memcpy(&reply[19], s_buildHash, sizeof(s_buildHash));
}

static void writeName(uint8_t *reply)
{
    /* iNav 7.1.0-RC1 fc_msp.c:1512-1520 streams systemConfig()->craftName.
     * There is no craft-name parameter here, so reply with an empty
     * NUL-terminated string instead of inventing a name. */
    reply[0] = '\0';
}

static void writeDataflashSummary(uint8_t *reply)
{
    /* iNav 7.1.0-RC1 fc_msp.c:312-324 takes the !USE_FLASHFS branch on a
     * board without flash: flags 0 (not ready), then zero sectors,
     * totalSize and usedSize. */
    reply[0] = 0;
    putU32(&reply[1], 0);
    putU32(&reply[5], 0);
    putU32(&reply[9], 0);
}

static bool imuAvailable(void)
{
    imuSample_t sample;

    return mspFcSnapshotImu(&sample);
}

static void writeStatus(uint8_t *reply)
{
    uint16_t sensorStatus = imuAvailable() ? MSP_FC_SENSOR_IMU : 0;

    putU16(&reply[0], MSP_FC_STATUS_CYCLE_TIME);
    putU16(&reply[2], 0);
    putU16(&reply[4], sensorStatus);
    putU32(&reply[6], mspFcSnapshotStatusFlags());
    reply[10] = MSP_FC_STATUS_PROFILE;
}

/*
 * MSP_STATUS_EX is MSP_STATUS plus load, arming flags and accelerometer
 * calibration bits (iNav/6.0/src/main/fc/fc_msp.c:428-449). There is no CPU
 * load accounting in this firmware, so averageSystemLoadPercent reports 0.
 */
static void writeStatusEx(uint8_t *reply)
{
    uint16_t sensorStatus = imuAvailable() ? MSP_FC_SENSOR_IMU : 0;
    uint32_t flags = mspFcSnapshotStatusFlags();

    putU16(&reply[0], MSP_FC_STATUS_CYCLE_TIME);
    putU16(&reply[2], 0);
    putU16(&reply[4], sensorStatus);
    putU32(&reply[6], flags);
    reply[10] = MSP_FC_STATUS_PROFILE;
    putU16(&reply[11], 0);
    putU16(&reply[13], (flags & MSP_FC_FLAG_ARM) ? MSP_FC_ARMING_FLAG_ARMED : 0);
    reply[15] = 0;
}

/*
 * MSP_SENSOR_STATUS (151), 9 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:408-418): isHardwareHealthy, then the gyro,
 * accelerometer, compass, barometer, GPS, rangefinder, pitot and optical-flow
 * hardware status bytes. The Configurator renders 0 as absent, 1 as healthy
 * and anything else as an error icon (js/serial_backend.js
 * sensor_status_update_icon).
 *
 * The first eight bytes come from the sensor-bus probe results; GPS is the
 * NMEA solution validity. No rangefinder, pitot-status or optical-flow driver
 * exists here, so those three report 0. Hardware health is 1 only when the
 * accgyro part is usable and no probed part ACKed with an unknown id: an
 * absent optional part (for example a board without a compass) is not a
 * hardware fault, while a part that answers but cannot be identified is.
 */
static uint8_t gpsStatusCode(void)
{
    gnssFix_t fix;

    if (gnssGetFix == NULL) {
        return 0;
    }
    memset(&fix, 0, sizeof(fix));
    return (gnssGetFix(&fix) && fix.valid) ? 1 : 0;
}

static bool sensorHardwareHealthy(const mspFcSensorHealth_t *health)
{
    return health->imuHealthy && !health->wrongIdPresent;
}

static void writeSensorStatus(uint8_t *reply)
{
    mspFcSensorHealth_t health;

    memset(&health, 0, sizeof(health));
    (void)mspFcSnapshotSensorHealth(&health);

    reply[0] = sensorHardwareHealthy(&health) ? 1 : 0;
    reply[1] = health.gyro;
    reply[2] = health.acc;
    reply[3] = health.mag;
    reply[4] = health.baro;
    reply[5] = gpsStatusCode();
    reply[6] = 0;
    reply[7] = 0;
    reply[8] = 0;
}

/*
 * iNav packSensorStatus() bitmap (iNav/6.0/src/main/fc/fc_msp_box.c:448-470):
 * acc bit0, baro bit1, mag bit2, GPS bit3, rangefinder bit4, optical-flow
 * bit5, pitot bit6, temperature bit7 and hardware-failure bit15. Only the
 * sensors this firmware has a source for are set; rangefinder, optical flow
 * and temperature have no driver, so those bits stay clear. The pitot bit
 * follows the accepted MSP airspeed frame count, the local equivalent of
 * iNav's "configured and detected" sensors() test.
 */
static uint16_t packSensorStatus(const mspFcSensorHealth_t *health)
{
    uint16_t status = 0;

    if (health->acc == 1) {
        status |= 1u << 0;
    }
    if (health->baro == 1) {
        status |= 1u << 1;
    }
    if (health->mag == 1) {
        status |= 1u << 2;
    }
    if (gpsStatusCode() == 1) {
        status |= 1u << 3;
    }
    if (mspSensorGetFrameCount() > 0) {
        status |= 1u << 6;
    }
    if (!sensorHardwareHealthy(health)) {
        status |= 1u << 15;
    }
    return status;
}

/*
 * MSP2_INAV_STATUS (0x2000), 18 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:452-470): cycleTime(u16), i2cErrorCounter
 * (u16), packSensorStatus()(u16), averageSystemLoad(u16), profile byte,
 * armingFlags(u32), boxModeFlags and mixerProfile. Configurator 8.0.1 reads
 * the first 13 bytes positionally and takes the last byte as the mixer
 * profile (js/msp/MSPHelper.js MSPV2_INAV_STATUS), so the box bitmap may be
 * any width below that. This firmware has 11 boxes, which fits one u32.
 *
 * i2cErrorCounter has no source: hw/hal_i2c.h exposes no error counter.
 * averageSystemLoad has no source: there is no CPU-load estimator.
 * This firmware has exactly one control profile, one battery profile and one
 * mixer profile, so the byte packs 1/1 and the trailing byte is 1 rather than
 * a fabricated multi-profile index.
 */
static void writeInavStatus(uint8_t *reply)
{
    mspFcSensorHealth_t health;

    memset(&health, 0, sizeof(health));
    (void)mspFcSnapshotSensorHealth(&health);

    putU16(&reply[0], mspFcSnapshotCycleTimeUs());
    putU16(&reply[2], 0);
    putU16(&reply[4], packSensorStatus(&health));
    putU16(&reply[6], 0);
    reply[8] = (uint8_t)((1u << 4) | 1u);
    putU32(&reply[9], mspFcSnapshotArmingFlags());
    putU32(&reply[13], mspFcSnapshotActiveBoxes());
    reply[17] = 1;
}

/*
 * MSP_ACTIVEBOXES (113), one u32
 * (iNav/6.0/src/main/fc/fc_msp.c:420-426). iNav packs bit i for the box at
 * index i of the MSP_BOXIDS reply (fc_msp_box.c:371-444), and Configurator
 * 8.0.1 maps bit i back through its AUX_CONFIG list, which is built in the
 * same MSP_BOXIDS order (js/fc.js isModeBitSet). This firmware replies
 * BOXIDS in boxId_e order, so mspFcSnapshotActiveBoxes() already carries the
 * right bit positions.
 */
static void writeActiveBoxes(uint8_t *reply)
{
    putU32(reply, mspFcSnapshotActiveBoxes());
}

static void writeServo(uint8_t *reply)
{
    uint16_t pulses[MSP_FC_MAX_SERVO_CHANNELS];
    uint8_t count = servoCount();

    memset(pulses, 0, sizeof(pulses));
    if (count > 0) {
        (void)mspFcSnapshotServo(pulses);
    }
    for (uint8_t i = 0; i < count; i++) {
        putU16(&reply[i * 2], pulses[i]);
    }
}

static void writeRc(uint8_t *reply)
{
    uint16_t us[MSP_FC_RC_CHANNELS];
    uint8_t rssi = 0;
    uint8_t count;

    memset(us, 0, sizeof(us));
    count = mspFcSnapshotRc(us, &rssi);
    if (count > MSP_FC_RC_CHANNELS) {
        count = MSP_FC_RC_CHANNELS;
    }
    for (uint8_t i = 0; i < MSP_FC_RC_CHANNELS; i++) {
        uint16_t value = i < count ? us[i] : 0;

        if (value != 0) {
            if (value < MSP_FC_RC_MIN_US) {
                value = MSP_FC_RC_MIN_US;
            } else if (value > MSP_FC_RC_MAX_US) {
                value = MSP_FC_RC_MAX_US;
            }
        }
        putU16(&reply[i * 2], value);
    }
    reply[MSP_FC_RC_CHANNELS * 2] = rssi;
}

static void writeAnalog(uint8_t *reply)
{
    mspFcAnalog_t analog;

    memset(&analog, 0, sizeof(analog));
    (void)mspFcSnapshotAnalog(&analog);
    reply[0] = analog.vbatDeciVolt > MSP_FC_ANALOG_MAX_VBAT
                   ? (uint8_t)MSP_FC_ANALOG_MAX_VBAT
                   : (uint8_t)analog.vbatDeciVolt;
    putU16(&reply[1], analog.mahDrawn);
    reply[3] = analog.rssi;
    putU16(&reply[4], analog.ampsCentiAmp);
}

static void writeRawImu(uint8_t *reply)
{
    imuSample_t sample;

    memset(&sample, 0, sizeof(sample));
    if (mspFcSnapshotImu(&sample)) {
        putI16(&reply[0], sample.ax);
        putI16(&reply[2], sample.ay);
        putI16(&reply[4], sample.az);
        putI16(&reply[6], sample.gx);
        putI16(&reply[8], sample.gy);
        putI16(&reply[10], sample.gz);
    } else {
        memset(reply, 0, 12);
    }
    /* imuSample_t carries no magnetometer; mx/my/mz stay zero. */
    memset(&reply[12], 0, 6);
}

static void writeAttitude(uint8_t *reply)
{
    int32_t roll = s_lastRollCdeg;
    int32_t pitch = s_lastPitchCdeg;
    int32_t yaw = s_lastYawCdeg;
    bool valid = false;

    if (mspFcSnapshotAttitude(&roll, &pitch, &yaw, &valid) && valid) {
        s_lastRollCdeg = roll;
        s_lastPitchCdeg = pitch;
        s_lastYawCdeg = yaw;
    } else {
        roll = s_lastRollCdeg;
        pitch = s_lastPitchCdeg;
        yaw = s_lastYawCdeg;
    }

    putI16(&reply[0], roll / 10);
    putI16(&reply[2], pitch / 10);
    yaw %= 36000;
    if (yaw < 0) {
        yaw += 36000;
    }
    putI16(&reply[4], yaw / 100);
}

static void writeUid(uint8_t *reply)
{
    uint32_t uid[3] = {0, 0, 0};

    (void)mspFcSnapshotUid(uid);
    for (size_t i = 0; i < sizeof(uid) / sizeof(uid[0]); i++) {
        putU32(&reply[i * 4], uid[i]);
    }
}

static void writeMotor(uint8_t *reply)
{
    uint16_t pulses[MSP_FC_MOTOR_COUNT];
    uint8_t count;

    memset(pulses, 0, sizeof(pulses));
    count = mspFcSnapshotMotors(pulses);
    if (count > MSP_FC_MOTOR_COUNT) {
        count = MSP_FC_MOTOR_COUNT;
    }
    for (uint8_t i = 0; i < MSP_FC_MOTOR_COUNT; i++) {
        putU16(&reply[i * 2], i < count ? pulses[i] : 0);
    }
}

static void writeMixer(uint8_t *reply)
{
    reply[0] = MSP_FC_MIXER_CUSTOM_AIRPLANE;
}

/*
 * The bridge implements one fixed-wing mixer, so the compile-time masks and
 * the local mixer index are the only sources of truth. FEATURE_GPS,
 * FEATURE_VBAT and FEATURE_CURRENT_METER stay clear: the GNSS binding and the
 * analog hooks are runtime choices and have no compile-time source here. The
 * LED strip is always compiled (main/led/status_led.c is unconditional).
 */
static uint32_t compileTimeFeatureMask(void)
{
    uint32_t mask = MSP_FC_FEATURE_LED_STRIP;

#if defined(TARGET_PWM_CHANNELS) && (TARGET_PWM_CHANNELS > 0)
    mask |= MSP_FC_FEATURE_PWM_OUTPUT;
#endif
#if (defined(TARGET_CRSF_TELEMETRY) && TARGET_CRSF_TELEMETRY) || \
    (defined(TARGET_IBUS_PORT) && (TARGET_IBUS_PORT >= 0))
    mask |= MSP_FC_FEATURE_TELEMETRY;
#endif
    return mask;
}

static void writeFeature(uint8_t *reply)
{
    putU32(reply, compileTimeFeatureMask());
}

/*
 * iNav's MSP2_INAV_MIXER payload (iNav/6.0/src/main/fc/fc_msp.c:1493-1501):
 * motorDirectionInverted, padding, motorstopOnLow, platformType, hasFlaps,
 * appliedMixerPreset(u16), MAX_SUPPORTED_MOTORS, MAX_SUPPORTED_SERVOS.
 * The bridge drives servos rather than motors, so the motor count is zero.
 */
static void writeInavMixer(uint8_t *reply)
{
    reply[0] = 0;
    reply[1] = 0;
    reply[2] = 0;
    reply[3] = MSP_FC_MIXER_PLATFORM_AIRPLANE;
    reply[4] = 0;
    putU16(&reply[5], MSP_FC_MIXER_CUSTOM_AIRPLANE);
    reply[7] = 0;
    reply[8] = MSP_FC_SERVO_CONFIG_COUNT;
}

static void writeBoxNames(uint8_t *reply)
{
    size_t offset = 0;

    for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {
        const char *name = rcModesBoxName((boxId_e)i);
        size_t length = strlen(name);

        memcpy(&reply[offset], name, length);
        offset += length;
        reply[offset++] = ';';
    }
}

static void writeBoxIds(uint8_t *reply)
{
    for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {
        reply[i] = rcModesBoxPermanentId((boxId_e)i);
    }
}

static void writeModeRanges(uint8_t *reply)
{
    size_t offset = 0;
    modeActivationCondition_t condition;

    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        if (!rcModesGetCondition(i, &condition)) {
            continue;
        }
        if ((unsigned)condition.modeId >= RC_MODES_BOX_COUNT) {
            continue;
        }
        reply[offset++] = rcModesBoxPermanentId(condition.modeId);
        reply[offset++] = condition.auxChannelIndex;
        reply[offset++] = condition.range.startStep;
        reply[offset++] = condition.range.endStep;
    }
}

static bool applyModeRange(const mspPacket_t *request)
{
    modeActivationCondition_t condition;
    boxId_e box;
    int slot = -1;

    if (request->dataSize != 4) {
        return false;
    }
    if (!rcModesBoxFromPermanentId(request->payload[0], &box)) {
        return false;
    }
    if (request->payload[1] >= MAX_MODE_ACTIVATION_CONDITION_COUNT ||
        request->payload[2] > MAX_MODE_RANGE_STEP ||
        request->payload[3] > MAX_MODE_RANGE_STEP) {
        return false;
    }

    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        modeActivationCondition_t current;

        if (rcModesGetCondition(i, &current) && current.modeId == box) {
            slot = (int)i;
            break;
        }
    }
    if (slot < 0) {
        for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
            modeActivationCondition_t current;

            if (rcModesGetCondition(i, &current) &&
                current.modeId == BOXID_NONE) {
                slot = (int)i;
                break;
            }
        }
    }
    if (slot < 0) {
        return false;
    }

    condition.modeId = box;
    condition.auxChannelIndex = request->payload[1];
    condition.range.startStep = request->payload[2];
    condition.range.endStep = request->payload[3];
    return rcModesSetCondition((uint8_t)slot, &condition);
}

static void writePidBank(uint8_t *reply)
{
    pidBank_t bank;
    size_t offset = 0;

    memset(&bank, 0, sizeof(bank));
    (void)mspFcSnapshotPidBank(&bank);
    for (int i = 0; i < PID_ITEM_COUNT; i++) {
        reply[offset++] = pidGainToWire(bank.pid[i].P);
        reply[offset++] = pidGainToWire(bank.pid[i].I);
        reply[offset++] = pidGainToWire(bank.pid[i].D);
        reply[offset++] = pidGainToWire(bank.pid[i].FF);
    }
}

/*
 * Mixer slot projection. The parameter table stores the travel as Q16
 * microseconds and the direction as a separate reverse flag; iNav's servo
 * params store min/max/middle endpoints plus a signed rate percentage.
 */
typedef struct {
    int32_t rateQ16;
    int32_t reverse;
    int32_t neutral;
} mspFcMixSlot_t;

static void buildMixParamName(char *out, size_t outLen, uint8_t channel,
                              const char *field)
{
    static const char prefix[] = "mix_";
    size_t pos = 0;

    if (outLen == 0) {
        return;
    }
    for (size_t i = 0; i + 1 < sizeof(prefix) && pos + 1 < outLen; i++) {
        out[pos++] = prefix[i];
    }
    if (pos + 1 < outLen) {
        out[pos++] = (char)('0' + (channel % 10));
    }
    if (pos + 1 < outLen) {
        out[pos++] = '_';
    }
    for (size_t i = 0; field[i] != '\0' && pos + 1 < outLen; i++) {
        out[pos++] = field[i];
    }
    out[pos] = '\0';
}

static bool readMixParam(uint8_t channel, const char *field, int32_t *out)
{
    char name[16];

    buildMixParamName(name, sizeof(name), channel, field);
    return paramGet(name, out);
}

static bool writeMixParam(uint8_t channel, const char *field, int32_t value)
{
    char name[16];

    buildMixParamName(name, sizeof(name), channel, field);
    return paramSet(name, value, NULL);
}

static bool readMixSlot(uint8_t channel, mspFcMixSlot_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!readMixParam(channel, "neutral", &out->neutral)) {
        return false;
    }
    if (!readMixParam(channel, "rate", &out->rateQ16)) {
        out->rateQ16 = 0;
    }
    if (!readMixParam(channel, "reverse", &out->reverse)) {
        out->reverse = 0;
    }
    return true;
}

static uint16_t clampPulseUs(int32_t value)
{
    if (value < 0) {
        return 0;
    }
    if (value > UINT16_MAX) {
        return UINT16_MAX;
    }
    return (uint16_t)value;
}

/*
 * MSP_SERVO_CONFIGURATIONS, 14 bytes per servo
 * (iNav/6.0/src/main/fc/fc_msp.c:494-505): min, max, middle, rate, two unused
 * bytes, the legacy forwardFromChannel byte (255) and a zero u32.
 *
 * 9 * 14 = 126 bytes fits the one-byte MSPv1 length field (< 255), so no v1
 * jumbo header and no v2 framing is needed for this command.
 */
static void writeServoConfigurations(uint8_t *reply)
{
    for (uint8_t channel = 0; channel < MSP_FC_SERVO_CONFIG_COUNT; channel++) {
        uint8_t *entry = &reply[channel * MSP_FC_SERVO_CONFIG_SIZE];
        mspFcMixSlot_t slot;
        int32_t travel;
        int8_t rate;

        if (!readMixSlot(channel, &slot)) {
            memset(entry, 0, MSP_FC_SERVO_CONFIG_SIZE);
            continue;
        }
        travel = slot.rateQ16 / 65536;
        if (travel < 0) {
            travel = -travel;
        }
        if (travel > MSP_FC_SERVO_TRAVEL_MAX_US) {
            travel = MSP_FC_SERVO_TRAVEL_MAX_US;
        }
        rate = (int8_t)(slot.reverse ? -MSP_FC_SERVO_RATE_FULL
                                     : MSP_FC_SERVO_RATE_FULL);

        putU16(&entry[0], clampPulseUs(slot.neutral - travel));
        putU16(&entry[2], clampPulseUs(slot.neutral + travel));
        putU16(&entry[4], clampPulseUs(slot.neutral));
        entry[6] = (uint8_t)rate;
        entry[7] = 0;
        entry[8] = 0;
        entry[9] = MSP_FC_SERVO_FORWARD_UNUSED;
        putU32(&entry[10], 0);
    }
}

static int handleModeRangeSet(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    (void)reply;
    (void)replySize;
    return applyModeRange(request) ? 0 : -1;
}

static int handleEepromWrite(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    (void)request;
    (void)reply;
    (void)replySize;
    return mspFcSaveConfig() ? 0 : -1;
}

static int handleSetName(const mspPacket_t *request, uint8_t *reply,
                         int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize > MSP_FC_MAX_NAME_LENGTH) {
        return -1;
    }
    /* iNav 7.1.0-RC1 fc_msp.c:3107-3114 writes systemConfig()->craftName.
     * This firmware has no craft-name parameter, so the request is validated
     * and ACKed but the name is not persisted. */
    return 0;
}

/*
 * iNav ignores the mixer index (iNav/6.0/src/main/fc/fc_msp.c:2786), but this
 * firmware only has the fixed-wing entry, so any other index is rejected
 * rather than reported as applied.
 */
static int handleMixerSet(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != 1) {
        return -1;
    }
    return request->payload[0] == MSP_FC_MIXER_CUSTOM_AIRPLANE ? 0 : -1;
}

/*
 * MSP_SET_SERVO_CONFIGURATION is 1 + 14 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:2101-2117). The trailing bytes are legacy
 * and ignored there as well. The write path maps the endpoints back onto the
 * mixer slot: middle becomes neutral, max - middle the travel and the sign of
 * the rate the reverse flag.
 */
static int handleServoConfigurationSet(const mspPacket_t *request, uint8_t *reply,
                                       int replySize)
{
    const uint8_t *payload = request->payload;
    uint8_t channel;
    uint16_t min;
    uint16_t max;
    uint16_t middle;
    int8_t rate;
    int32_t travel;

    (void)reply;
    (void)replySize;
    if (request->dataSize != 1 + 14) {
        return -1;
    }
    channel = payload[0];
    if (channel >= MSP_FC_SERVO_CONFIG_COUNT) {
        return -1;
    }
    min = readU16(&payload[1]);
    max = readU16(&payload[3]);
    middle = readU16(&payload[5]);
    rate = (int8_t)payload[7];
    if (middle < min || middle > max) {
        return -1;
    }
    travel = (int32_t)max - (int32_t)middle;
    if (travel <= 0 || travel > MSP_FC_SERVO_TRAVEL_MAX_US) {
        return -1;
    }
    if (!writeMixParam(channel, "neutral", middle) ||
        !writeMixParam(channel, "rate", travel << 16) ||
        !writeMixParam(channel, "reverse", rate < 0 ? 1 : 0)) {
        return -1;
    }
    return 0;
}

static int findParamIndex(const char *name)
{
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        if (def != NULL && strcmp(def->name, name) == 0) {
            return i;
        }
    }
    return -1;
}

/*
 * MSP2_COMMON_SETTING request framing
 * (iNav/6.0/src/main/fc/fc_msp.c:3319-3330): either a NUL-terminated setting
 * name, or a zero byte followed by the absolute uint16 index. iNav resolves
 * names case-sensitively (settingFind), so exact strcmp is faithful.
 */
static bool settingRequest(const mspPacket_t *request, int *index,
                           size_t *headerLength)
{
    const uint8_t *payload = request->payload;
    size_t header = 0;
    int found = -1;

    if (request->dataSize == 0) {
        return false;
    }
    if (payload[0] == 0) {
        header = 3;
        if (request->dataSize < header) {
            return false;
        }
        found = (int)readU16(&payload[1]);
    } else {
        while (header < request->dataSize && payload[header] != '\0') {
            header++;
        }
        if (header >= request->dataSize) {
            return false;
        }
        header++;
        found = findParamIndex((const char *)payload);
    }
    if (found < 0 || found >= paramCount()) {
        return false;
    }
    *index = found;
    if (headerLength != NULL) {
        *headerLength = header;
    }
    return true;
}

/* iNav setting types have no signed 32-bit variant: every 4-byte local value
 * is reported as VAR_UINT32 and read back as a raw 32-bit payload. */
static int paramWireSize(paramType_t type)
{
    switch (type) {
    case PARAM_U8:
    case PARAM_BOOL:
        return 1;
    case PARAM_U16:
        return 2;
    case PARAM_U32:
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    default:
        return 4;
    }
}

static uint8_t paramSettingType(paramType_t type)
{
    switch (type) {
    case PARAM_U8:
    case PARAM_BOOL:
        return MSP_SETTING_TYPE_U8;
    case PARAM_U16:
        return MSP_SETTING_TYPE_U16;
    case PARAM_U32:
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    default:
        return MSP_SETTING_TYPE_U32;
    }
}

static void writeWireValue(uint8_t *dst, int32_t value, int size)
{
    switch (size) {
    case 1:
        dst[0] = (uint8_t)value;
        break;
    case 2:
        putU16(dst, (uint16_t)value);
        break;
    default:
        putU32(dst, (uint32_t)value);
        break;
    }
}

static int handleSettingRead(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    int index;
    const paramDef_t *def;
    int32_t value = 0;
    int size;

    if (!settingRequest(request, &index, NULL)) {
        return -1;
    }
    def = paramAt(index);
    if (def == NULL) {
        return -1;
    }
    size = paramWireSize(def->type);
    if (size > replySize || !paramGet(def->name, &value)) {
        return -1;
    }
    writeWireValue(reply, value, size);
    return size;
}

/*
 * MSP2_COMMON_SETTING_INFO layout (iNav/6.0/src/main/fc/fc_msp.c:3428-3500):
 * name, pgId(u16), type, section, mode, min(u32), max(u32), index(u16),
 * profile/count(u8,u8), then the raw value. MASTER_VALUE settings always send
 * two zero profile bytes, so the size is fixed per value type.
 */
static int handleSettingInfo(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    int index;
    const paramDef_t *def;
    const pgRegistryEntry_t *group;
    size_t nameLength;
    size_t offset;
    int32_t value = 0;
    int valueSize;
    int length;

    if (!settingRequest(request, &index, NULL)) {
        return -1;
    }
    def = paramAt(index);
    if (def == NULL) {
        return -1;
    }
    group = pgRegistryFindByParam(def->name);
    if (group == NULL) {
        return -1;
    }
    nameLength = strlen(def->name) + 1;
    valueSize = paramWireSize(def->type);
    length = (int)nameLength + 2 + 1 + 1 + 1 + 4 + 4 + 2 + 2 + valueSize;
    if (length > replySize) {
        return -1;
    }

    memcpy(reply, def->name, nameLength);
    offset = nameLength;
    putU16(&reply[offset], group->id);
    offset += 2;
    reply[offset++] = paramSettingType(def->type);
    reply[offset++] = MSP_SETTING_SECTION_MASTER;
    reply[offset++] = MSP_SETTING_MODE_DIRECT;
    putU32(&reply[offset], (uint32_t)def->min);
    offset += 4;
    putU32(&reply[offset], (uint32_t)def->max);
    offset += 4;
    putU16(&reply[offset], (uint16_t)index);
    offset += 2;
    reply[offset++] = 0;
    reply[offset++] = 0;
    (void)paramGet(def->name, &value);
    writeWireValue(&reply[offset], value, valueSize);
    offset += (size_t)valueSize;
    return (int)offset;
}

/*
 * iNav routes writes through MSP2_COMMON_SET_SETTING and rejects an
 * out-of-range value with MSP_RESULT_ERROR without touching storage
 * (iNav/6.0/src/main/fc/fc_msp.c:3332-3425). paramSet() clamps instead, so the
 * bound check happens here first.
 */
static int handleSettingWrite(const mspPacket_t *request, uint8_t *reply,
                              int replySize)
{
    int index;
    const paramDef_t *def;
    size_t header = 0;
    int valueSize;
    int32_t value;
    int32_t applied;

    (void)reply;
    (void)replySize;
    if (!settingRequest(request, &index, &header)) {
        return -1;
    }
    def = paramAt(index);
    if (def == NULL) {
        return -1;
    }
    valueSize = paramWireSize(def->type);
    if ((int)request->dataSize != (int)header + valueSize) {
        return -1;
    }
    switch (valueSize) {
    case 1:
        value = (int32_t)request->payload[header];
        break;
    case 2:
        value = (int32_t)readU16(&request->payload[header]);
        break;
    default:
        value = (int32_t)readU32(&request->payload[header]);
        break;
    }
    if (value < def->min || value > def->max) {
        return -1;
    }
    if (!paramSet(def->name, value, &applied)) {
        return -1;
    }
    return 0;
}

/*
 * MSP2_COMMON_PG_LIST reports (pgId, firstSettingIndex, lastSettingIndex)
 * triples (iNav/6.0/src/main/fc/fc_msp.c:3502-3524). A request may carry one
 * uint16 id to select a single group; without a payload every registered
 * group that owns parameters is reported.
 */
static int handlePgList(const mspPacket_t *request, uint8_t *reply, int replySize)
{
    uint16_t first = 0;
    uint16_t last = 0;
    bool filtered = request->dataSize >= 2;
    int total = 0;
    size_t offset = 0;

    if (filtered) {
        first = readU16(request->payload);
        last = first;
    }
    for (int i = 0; i < pgRegistryCount(); i++) {
        const pgRegistryEntry_t *entry = pgRegistryAt(i);

        if (entry == NULL) {
            continue;
        }
        if (filtered && (entry->id < first || entry->id > last)) {
            continue;
        }
        if (pgRegistryParamRange(entry, NULL, NULL)) {
            total += 6;
        }
    }
    if (total > replySize) {
        return -1;
    }
    for (int i = 0; i < pgRegistryCount(); i++) {
        const pgRegistryEntry_t *entry = pgRegistryAt(i);
        uint16_t start = 0;
        uint16_t end = 0;

        if (entry == NULL) {
            continue;
        }
        if (filtered && (entry->id < first || entry->id > last)) {
            continue;
        }
        if (!pgRegistryParamRange(entry, &start, &end)) {
            continue;
        }
        putU16(&reply[offset], entry->id);
        putU16(&reply[offset + 2], start);
        putU16(&reply[offset + 4], end);
        offset += 6;
    }
    return total;
}

/*
 * Configurator page commands.
 *
 * Every payload is copied from the iNav 6.0 handler named at the writer, and
 * every value names the firmware state behind it. A field with no source in
 * this firmware reports the protocol's neutral value plus a comment naming the
 * missing source; no value is guessed.
 */

static int32_t paramValue(const char *name, int32_t fallback)
{
    int32_t value = fallback;

    (void)paramGet(name, &value);
    return value;
}

/*
 * iNav getAirspeedEstimate() is Bernoulli-derived cm/s
 * (iNav/6.0/src/main/sensors/pitotmeter.c:269) built from the calibrated
 * differential pressure. mspSensorCalculateAirspeedCms() is NOT used: its
 * int32 pressure is divided by 10000 while the sensor stores float Pa (see
 * main/protocol/msp/AGENTS.md KNOWN ISSUES). This rebuilds the same estimate
 * main/bridge/msp_to_crsf.c:55-69 publishes.
 */
static int32_t airspeedCms(void)
{
    const float rho = 1.225f;
    float dp;
    float speed;

    if (!mspSensorIsValid() || !mspSensorIsCalibrated()) {
        return 0;
    }
    dp = fabsf(mspSensorGetDiffPressure() - mspSensorGetPressureZero());
    if (dp <= 0.0f) {
        return 0;
    }
    speed = sqrtf(2.0f * dp / rho) * 100.0f;
    if (speed >= (float)INT32_MAX) {
        return INT32_MAX;
    }
    return (int32_t)speed;
}

/*
 * MSP2_INAV_ANALOG (0x2002), 24 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:659-670): flags(u8), vbat(u16, 0.01 V),
 * amperage(u16, 0.01 A), power(u32, 0.01 W), mAh drawn(u32), mWh drawn(u32),
 * remaining capacity(u32), percentage(u8), RSSI(u16).
 *
 * iNav keeps vbat in 0.01 V (iNav/6.0/src/main/sensors/battery.c:87) and
 * derives power as amperage * vbat / 100 (battery.c:633); mspFcSnapshotAnalog
 * carries 0.1 V and 0.01 A, so only the voltage needs rescaling.
 * The state flags, mWh counter, remaining capacity and percentage have no
 * source: this firmware has no battery/current sensor and no capacity
 * configuration, so they stay at the not-present neutral value.
 * iNav 6.0's handler has no airspeed field; airspeed is MSP2_INAV_AIR_SPEED.
 */
static void writeInavAnalog(uint8_t *reply)
{
    mspFcAnalog_t analog;
    int32_t vbatCentiVolt;
    int32_t power;

    memset(&analog, 0, sizeof(analog));
    (void)mspFcSnapshotAnalog(&analog);

    vbatCentiVolt = (int32_t)analog.vbatDeciVolt * 10;
    if (vbatCentiVolt > (int32_t)UINT16_MAX) {
        vbatCentiVolt = (int32_t)UINT16_MAX;
    }
    power = ((int32_t)analog.ampsCentiAmp * vbatCentiVolt) / 100;

    reply[0] = 0;
    putU16(&reply[1], (uint16_t)vbatCentiVolt);
    putU16(&reply[3], analog.ampsCentiAmp);
    putU32(&reply[5], (uint32_t)power);
    putU32(&reply[9], analog.mahDrawn);
    putU32(&reply[13], 0);
    putU32(&reply[17], 0);
    reply[21] = 0;
    putU16(&reply[22], analog.rssi);
}

/* MSP2_INAV_AIR_SPEED (0x2009), 4 bytes u32 cm/s
 * (iNav/6.0/src/main/fc/fc_msp.c:1485-1489). */
static void writeAirSpeed(uint8_t *reply)
{
    putU32(reply, (uint32_t)airspeedCms());
}

/* Local port-enum provider projected onto iNav's serialrx enum, so the
 * Configurator's Receiver page names the right protocol. */
static uint8_t inavSerialRxProvider(void)
{
    int32_t provider = 0;

    if (!paramGet("serialrx_provider", &provider)) {
        return 0;
    }
    switch (provider) {
    case PORT_PROVIDER_CRSF:
        return MSP_FC_SERIALRX_CRSF;
    case PORT_PROVIDER_IBUS:
        return MSP_FC_SERIALRX_IBUS;
    case PORT_PROVIDER_SBUS:
        return MSP_FC_SERIALRX_SBUS;
    default:
        return 0;
    }
}

/*
 * MSP_RX_CONFIG (44), 24 bytes (iNav/6.0/src/main/fc/fc_msp.c:1009-1028).
 * The provider comes from the serialrx_provider parameter. maxcheck/mincheck
 * have no local parameter (this firmware arms from a mode box, not from stick
 * positions), so iNav's defaults are reported. rx_min_usec/rx_max_usec report
 * the band the receiver layer actually accepts (main/rc/rc_channels.h:10-11).
 * spektrum_sat_bind, the Betaflight compatibility bytes and the camera angle
 * stay zero.
 */
static void writeRxConfig(uint8_t *reply)
{
    reply[0] = inavSerialRxProvider();
    putU16(&reply[1], MSP_FC_MAX_CHECK_US);
    putU16(&reply[3], RC_CHANNEL_CENTER_US);
    putU16(&reply[5], MSP_FC_MIN_CHECK_US);
    reply[7] = 0;
    putU16(&reply[8], RC_CHANNEL_MIN_US);
    putU16(&reply[10], RC_CHANNEL_MAX_US);
    reply[12] = 0;
    reply[13] = 0;
    putU16(&reply[14], 0);
    reply[16] = 0;
    putU32(&reply[17], 0);
    reply[21] = 0;
    reply[22] = 0;
    reply[23] = MSP_FC_RX_TYPE_SERIAL;
}

/*
 * MSP2_INAV_MISC (0x2003), 41 bytes (iNav/6.0/src/main/fc/fc_msp.c:808-850).
 * midrc is the fixed RC centre. maxthrottle/mincommand project the PWM output
 * range parameters (the throttle endpoints of this fixed-wing mixer).
 * failsafe_throttle is the compiled failsafe pulse. rssi_channel is zero
 * because RSSI comes from the CRSF link quality, not an auxiliary channel.
 * Every battery/compass field has no source (no battery meter, no compass
 * declination parameter) and reports zero.
 */
static void writeInavMisc(uint8_t *reply)
{
    putU16(&reply[0], RC_CHANNEL_CENTER_US);
    putU16(&reply[2], 0);
    putU16(&reply[4], (uint16_t)paramValue("pwm_max_us",
                                           MSP_FC_PULSE_RANGE_MAX_US));
    putU16(&reply[6], (uint16_t)paramValue("pwm_min_us",
                                           MSP_FC_PULSE_RANGE_MIN_US));
#if defined(TARGET_PWM_FAILSAFE_US)
    putU16(&reply[8], TARGET_PWM_FAILSAFE_US);
#else
    putU16(&reply[8], RC_CHANNEL_CENTER_US);
#endif
    reply[10] = MSP_FC_GPS_PROVIDER_NMEA;
    reply[11] = 0;
    reply[12] = 0;
    reply[13] = 0;
    putU16(&reply[14], 0);
    putU16(&reply[16], 0);
    reply[18] = 0;
    reply[19] = 0;
    putU16(&reply[20], 0);
    putU16(&reply[22], 0);
    putU16(&reply[24], 0);
    putU16(&reply[26], 0);
    putU32(&reply[28], 0);
    putU32(&reply[32], 0);
    putU32(&reply[36], 0);
    reply[40] = 0;
}

/*
 * MSP2_INAV_MISC2 (0x203A), 10 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:858-866): on time(u32 s), flight time(u32 s),
 * throttle percentage(u8), auto-throttle flag(u8).
 * On time comes from the monotonic platform clock. There is no flight timer,
 * so flight time stays zero. The percentage is the throttle stick position
 * from the RC snapshot (AETR index 2); no motor telemetry exists. Navigation
 * never owns the throttle here, so the auto flag is zero.
 */
static void writeInavMisc2(uint8_t *reply)
{
    uint16_t us[MSP_FC_RC_CHANNELS];
    uint8_t count;
    int32_t percent = 0;

    memset(us, 0, sizeof(us));
    count = mspFcSnapshotRc(us, NULL);
    if (count > 2 && us[2] != 0) {
        percent = ((int32_t)us[2] - RC_CHANNEL_MIN_US) * 100 /
                  (RC_CHANNEL_MAX_US - RC_CHANNEL_MIN_US);
        if (percent < 0) {
            percent = 0;
        } else if (percent > 100) {
            percent = 100;
        }
    }

    putU32(&reply[0], platformMillis() / 1000u);
    putU32(&reply[4], 0);
    reply[8] = (uint8_t)percent;
    reply[9] = 0;
}

/*
 * MSP2_INAV_BATTERY_CONFIG (0x2005), 29 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:869-893).
 * No battery monitor exists, so the meter scale, voltage source, cell count,
 * cell thresholds, current scale/offset and capacity profile all have no
 * source and report zero (the neutral values for a disabled meter).
 */
static void writeInavBatteryConfig(uint8_t *reply)
{
    memset(reply, 0, MSP_FC_INAV_BATTERY_CONFIG_SIZE);
}

/*
 * MSP_ARMING_CONFIG (61), 2 bytes (iNav/6.0/src/main/fc/fc_msp.c:672-675).
 * The first byte is the legacy auto-disarm delay that iNav always sends as 0.
 * disarm_kill_switch has no parameter here, so the disabled value is reported.
 */
static void writeArmingConfig(uint8_t *reply)
{
    reply[0] = 0;
    reply[1] = 0;
}

/*
 * MSP_BOARD_ALIGNMENT (38), 6 bytes (iNav/6.0/src/main/fc/fc_msp.c:978-982).
 * Mounting is held as the imu_axis_perm/imu_axis_sign axis map
 * (main/config/param_defaults.c), not as a deci-degree rotation, so the
 * rotation angles have no source and report zero.
 */
static void writeBoardAlignment(uint8_t *reply)
{
    putU16(&reply[0], 0);
    putU16(&reply[2], 0);
    putU16(&reply[4], 0);
}

/*
 * MSP_SENSOR_ALIGNMENT (126), 4 bytes
 * (iNav/7.1/src/main/fc/fc_msp.c:1206-1219): gyro, acc, mag and opflow
 * alignment. This firmware has no sensor-alignment setting, so all four
 * report zero.
 */
static void writeSensorAlignment(uint8_t *reply)
{
    memset(reply, 0, MSP_FC_SENSOR_ALIGNMENT_SIZE);
}

/*
 * MSP_ADVANCED_CONFIG (90), 9 bytes
 * (iNav/7.1/src/main/fc/fc_msp.c:1221-1229): gyroSyncDenominator(1),
 * pidProcessDenom(1), useUnsyncedPwm(1), motorPwmProtocol(1),
 * motorPwmRate(u16), servoPwmRate(u16), trailing(1).
 * There is no motor output, so motorPwmProtocol and motorPwmRate are 0.
 * servoPwmRate is the PWM output rate, the compile-time
 * TARGET_PWM_FREQ_HZ (main/target_config.h:62) applied by
 * main/pwm/pwm_output.c:118.
 */
static void writeAdvancedConfig(uint8_t *reply)
{
    reply[0] = 1;
    reply[1] = 1;
    reply[2] = 1;
    reply[3] = 0;
    putU16(&reply[4], 0);
    putU16(&reply[6], (uint16_t)MSP_FC_SERVO_PWM_RATE);
    reply[8] = 0;
}

/*
 * MSP_VTX_CONFIG (88), one byte
 * (iNav/7.1/src/main/fc/fc_msp.c:1438-1467, !USE_VTX_CONTROL branch).
 * The Configurator reads device_type and stops at VTX.DEV_UNKNOWN
 * (js/msp/MSPHelper.js; js/vtx.js), which is 0xFF
 * (iNav/7.1/src/main/drivers/vtx_common.h:63). This board has no VTX, so the
 * reply is exactly that one byte: extra fields would desynchronise the client.
 */
static void writeVtxConfig(uint8_t *reply)
{
    reply[0] = 0xFF;
}

/*
 * MSP_CURRENT_METER_CONFIG (40), 7 bytes
 * (iNav/7.1/src/main/fc/fc_msp.c:998-1003): scale(u16), offset(u16),
 * type(1), capacity(u16). This board has no current sensor, so every field
 * is zero.
 */
static void writeCurrentMeterConfig(uint8_t *reply)
{
    memset(reply, 0, MSP_FC_CURRENT_METER_CONFIG_SIZE);
}

/*
 * MSP_SENSOR_CONFIG (96), 6 bytes (iNav/6.0/src/main/fc/fc_msp.c:1283-1308):
 * acc, baro, mag, pitot, rangefinder and optical-flow hardware ids.
 * TARGET_FC_GY87 probes the GY-87 IMU/baro/mag at runtime, so autodetect is
 * the id that describes it; every other target has no such device and reports
 * NONE. The MSP pitot is the only airspeed source. No rangefinder or
 * optical-flow driver exists, so both report NONE.
 */
static void writeSensorConfig(uint8_t *reply)
{
#if defined(TARGET_FC_GY87)
    reply[0] = MSP_FC_ACC_AUTODETECT;
    reply[1] = MSP_FC_BARO_AUTODETECT;
    reply[2] = MSP_FC_MAG_AUTODETECT;
#else
    reply[0] = MSP_FC_SENSOR_NONE;
    reply[1] = MSP_FC_SENSOR_NONE;
    reply[2] = MSP_FC_SENSOR_NONE;
#endif
    reply[3] = MSP_FC_PITOT_MSP;
    reply[4] = MSP_FC_SENSOR_NONE;
    reply[5] = MSP_FC_SENSOR_NONE;
}

/*
 * MSP2_INAV_RATE_PROFILE (0x2007), 15 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:694-715).
 * The control law uses fixed limits (main/control/setpoint.h); no expo or rate
 * profile is stored, so every field reports zero.
 */
static void writeRateProfile(uint8_t *reply)
{
    memset(reply, 0, MSP_FC_RATE_PROFILE_SIZE);
}

/*
 * MSP2_INAV_OUTPUT_MAPPING (0x200A): one usage-flags byte per output, with PPM
 * and PWM inputs skipped (iNav/6.0/src/main/fc/fc_msp.c:1540-1544). Every
 * local output is a servo-class PWM channel driven by the mixer, so
 * TIM_USE_SERVO is reported for each.
 */
static void writeOutputMapping(uint8_t *reply)
{
#if MSP_FC_OUTPUT_MAPPING_COUNT > 0
    for (uint8_t i = 0; i < MSP_FC_OUTPUT_MAPPING_COUNT; i++) {
        reply[i] = MSP_FC_TIM_USE_SERVO;
    }
#else
    (void)reply;
#endif
}

/*
 * MSP2_INAV_SAFEHOME (0x2038): one request byte (the home index) and a reply
 * of index, enabled, lat, lon (iNav/6.0/src/main/fc/fc_msp.c:1672-1684).
 * There is no safe-home store in this firmware, so a valid index reports a
 * disabled home at 0/0 and an out-of-range index is an error, as in iNav.
 */
static int handleSafeHome(const mspPacket_t *request, uint8_t *reply,
                          int replySize)
{
    uint8_t index;

    if (request->dataSize < 1 || replySize < MSP_FC_SAFEHOME_SIZE) {
        return -1;
    }
    index = request->payload[0];
    if (index >= MSP_FC_MAX_SAFE_HOMES) {
        return -1;
    }
    memset(reply, 0, MSP_FC_SAFEHOME_SIZE);
    reply[0] = index;
    return MSP_FC_SAFEHOME_SIZE;
}

/*
 * MSP_ALTITUDE (109), 10 bytes (iNav/6.0/src/main/fc/fc_msp.c:618-626):
 * u32 estimated position Z (cm, down positive), u16 velocity Z (cm/s),
 * u32 barometer altitude (cm).
 * Z comes from the local position estimator and is negated because position.h
 * keeps "positive up" altitude; the NED vDown is already down positive. The
 * barometer sample carries pressure only (main/sensors/bmp180.h), so the
 * absolute barometric altitude has no source and reports zero.
 */
static void writeAltitude(uint8_t *reply)
{
    int32_t zCm = 0;
    int16_t velocityCmS = 0;

    if (positionGet != NULL) {
        const position_t *position = positionGet();

        if (position != NULL && position->valid) {
            zCm = (int32_t)(-(int64_t)(position->altMm / 10));
            velocityCmS =
                (int16_t)(((int64_t)position->vDown * 100) / 65536);
        }
    }
    putU32(&reply[0], (uint32_t)zCm);
    putU16(&reply[4], (uint16_t)velocityCmS);
    putU32(&reply[6], 0);
}

/*
 * MSP_RAW_GPS (106), 18 bytes (iNav/6.0/src/main/fc/fc_msp.c:905-914).
 * The values come from the NMEA fix; with no fix (the bench case) or a stale
 * one the parser reports invalid and the neutral zero frame is sent rather
 * than a stale position. iNav packs gpsSol.llh.alt / 100 with alt in cm, which
 * is metres here (altMm / 1000) and keeps the same uint16 truncation.
 */
static void writeRawGps(uint8_t *reply)
{
    gnssFix_t fix;

    memset(&fix, 0, sizeof(fix));
    if (gnssGetFix != NULL && gnssGetFix(&fix) && fix.valid) {
        reply[0] = fix.fixType;
        reply[1] = fix.satellites;
        putU32(&reply[2], (uint32_t)fix.latE7);
        putU32(&reply[6], (uint32_t)fix.lonE7);
        putU16(&reply[10], (uint16_t)(fix.altMm / 1000));
        putU16(&reply[12], (uint16_t)fix.speedCms);
        putU16(&reply[14], (uint16_t)fix.courseCdeg);
        putU16(&reply[16], fix.hdop);
        return;
    }
    memset(reply, 0, MSP_FC_RAW_GPS_SIZE);
}

/*
 * MSP_COMP_GPS (107), 5 bytes (iNav/6.0/src/main/fc/fc_msp.c:916-920):
 * distance home (u16, metres), direction home (u16, centidegrees), heartbeat.
 * Distance and bearing are derived from the local position estimator relative
 * to the home origin (main/nav/position.h); iNav converts its centimetre home
 * distance to metres the same way (navigation/navigation.c:2873). There is no
 * per-frame GPS heartbeat flag in nmea.c, so the heartbeat byte reports 0.
 */
static void writeCompGps(uint8_t *reply)
{
    uint16_t distanceM = 0;
    uint16_t bearingCdeg = 0;

    if (positionGet != NULL) {
        const position_t *position = positionGet();

        if (position != NULL && position->valid && position->originSet) {
            double northCm = (double)position->northCm;
            double eastCm = (double)position->eastCm;
            double distanceCm = sqrt(northCm * northCm + eastCm * eastCm);
            double bearingDeg = atan2(eastCm, northCm) * 57.29577951308232;

            if (bearingDeg < 0.0) {
                bearingDeg += 360.0;
            }
            if (distanceCm / 100.0 >= (double)UINT16_MAX) {
                distanceM = UINT16_MAX;
            } else {
                distanceM = (uint16_t)(distanceCm / 100.0);
            }
            if (bearingDeg < 360.0) {
                bearingCdeg = (uint16_t)(bearingDeg * 100.0);
            }
        }
    }
    putU16(&reply[0], distanceM);
    putU16(&reply[2], bearingCdeg);
    reply[4] = 0;
}

/*
 * MSP_SET_RX_CONFIG (45), 24 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:2794-2818). iNav validates the length only.
 * Only the provider has a local store, so it is projected back onto the port
 * enum and an unsupported provider is rejected instead of silently ignored.
 * The stick checks and pulse window are range-checked against iNav's own
 * limits and then acknowledged without persisting: no parameter holds them.
 */
static int handleRxConfigSet(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    const uint8_t *payload = request->payload;
    int32_t provider;
    uint16_t mincheck;
    uint16_t maxcheck;
    uint16_t rxMin;
    uint16_t rxMax;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_RX_CONFIG_SIZE) {
        return -1;
    }
    switch (payload[0]) {
    case MSP_FC_SERIALRX_CRSF:
        provider = PORT_PROVIDER_CRSF;
        break;
    case MSP_FC_SERIALRX_IBUS:
        provider = PORT_PROVIDER_IBUS;
        break;
    case MSP_FC_SERIALRX_SBUS:
        provider = PORT_PROVIDER_SBUS;
        break;
    default:
        return -1;
    }
    if (payload[23] > MSP_FC_RX_TYPE_SIM) {
        return -1;
    }
    maxcheck = readU16(&payload[1]);
    mincheck = readU16(&payload[5]);
    rxMin = readU16(&payload[8]);
    rxMax = readU16(&payload[10]);
    if (mincheck >= maxcheck || rxMin >= rxMax) {
        return -1;
    }
    if (rxMin < MSP_FC_RX_PULSE_MIN_US || rxMax > MSP_FC_RX_PULSE_MAX_US) {
        return -1;
    }
    return paramSet("serialrx_provider", provider, NULL) ? 0 : -1;
}

/*
 * MSP2_INAV_SET_MISC (0x2004), 41 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:1986-2048).
 * maxthrottle and mincommand map onto the PWM output range parameters, which
 * are the throttle endpoints of this fixed-wing mixer, and are rejected rather
 * than clamped when they would break the range the PWM HAL accepts
 * (500 <= min < max <= 2500, main/pwm/pwm_output.h). iNav rejects an unknown
 * rssi channel, voltage source or capacity unit after reading the frame; those
 * are rejected here too. The remaining fields (failsafe throttle, magnetic
 * declination, meter scales, capacity) have no local parameter.
 */
static int handleInavMiscSet(const mspPacket_t *request, uint8_t *reply,
                             int replySize)
{
    const uint8_t *payload = request->payload;
    int32_t maxThrottle;
    int32_t minCommand;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_INAV_MISC_SIZE) {
        return -1;
    }
    if (payload[13] > MSP_FC_MAX_RC_CHANNEL_COUNT) {
        return -1;
    }
    if (payload[18] != MSP_FC_BAT_VOLTAGE_RAW &&
        payload[18] != MSP_FC_BAT_VOLTAGE_SAG_COMP) {
        return -1;
    }
    if (payload[40] != MSP_FC_BAT_CAPACITY_MAH &&
        payload[40] != MSP_FC_BAT_CAPACITY_MWH) {
        return -1;
    }
    maxThrottle = readU16(&payload[4]);
    minCommand = readU16(&payload[6]);
    if (maxThrottle < MSP_FC_PULSE_RANGE_MIN_US ||
        maxThrottle > MSP_FC_PULSE_RANGE_MAX_US) {
        return -1;
    }
    if (minCommand < 500 || minCommand >= maxThrottle) {
        return -1;
    }
    if (!paramSet("pwm_max_us", maxThrottle, NULL)) {
        return -1;
    }
    return paramSet("pwm_min_us", minCommand, NULL) ? 0 : -1;
}

/*
 * MSP2_INAV_SET_BATTERY_CONFIG (0x2006), 29 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:2050-2086). iNav rejects an unknown voltage
 * source or capacity unit; the same two checks run here. No battery meter
 * configuration exists in this firmware, so a validated frame is acknowledged
 * without changing state.
 */
static int handleInavBatteryConfigSet(const mspPacket_t *request,
                                      uint8_t *reply, int replySize)
{
    const uint8_t *payload = request->payload;

    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_INAV_BATTERY_CONFIG_SIZE) {
        return -1;
    }
    if (payload[2] != MSP_FC_BAT_VOLTAGE_RAW &&
        payload[2] != MSP_FC_BAT_VOLTAGE_SAG_COMP) {
        return -1;
    }
    if (payload[28] != MSP_FC_BAT_CAPACITY_MAH &&
        payload[28] != MSP_FC_BAT_CAPACITY_MWH) {
        return -1;
    }
    return 0;
}

/*
 * MSP_SET_ARMING_CONFIG (62), 2 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:1800-1806): the legacy auto-disarm byte is
 * swallowed and disarm_kill_switch must be 0 or 1. No arming configuration is
 * stored here, so a validated frame is acknowledged without changing state.
 */
static int handleArmingConfigSet(const mspPacket_t *request, uint8_t *reply,
                                 int replySize)
{
    (void)reply;
    (void)replySize;
    if (request->dataSize != MSP_FC_ARMING_CONFIG_SIZE) {
        return -1;
    }
    if (request->payload[1] > 1) {
        return -1;
    }
    return 0;
}

/*
 * MSP_SET_BOARD_ALIGNMENT (39), 6 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:2750-2758). iNav validates the length only;
 * the rotation has no local store (mounting is the imu_axis_perm/sign axis
 * map), so a validated frame is acknowledged without changing state.
 */
static int handleBoardAlignmentSet(const mspPacket_t *request, uint8_t *reply,
                                   int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == MSP_FC_BOARD_ALIGNMENT_SIZE ? 0 : -1;
}

/*
 * MSP_SET_SENSOR_CONFIG (97), 6 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:2330-2358). iNav validates the length only
 * and stores the hardware ids; this firmware keeps no hardware-id parameter
 * (the GY-87 devices are detected at runtime), so a validated frame is
 * acknowledged without changing state.
 */
static int handleSensorConfigSet(const mspPacket_t *request, uint8_t *reply,
                                 int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == MSP_FC_SENSOR_CONFIG_SIZE ? 0 : -1;
}

/*
 * MSP2_INAV_SET_RATE_PROFILE (0x2008), 15 bytes
 * (iNav/6.0/src/main/fc/fc_msp.c:1899-1938). iNav pushes the rates through
 * constrain(); this firmware stores no rate profile (the control law uses
 * fixed limits), so a validated frame is acknowledged without changing state.
 */
static int handleRateProfileSet(const mspPacket_t *request, uint8_t *reply,
                                int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == MSP_FC_RATE_PROFILE_SIZE ? 0 : -1;
}

/*
 * MSP_BATTERY_CONFIG (32) and MSP_SET_BATTERY_CONFIG (33) are the MultiWii
 * legacy ids. iNav 6.0 removed both: msp_protocol.h has no definition and
 * fc_msp.c has no case (only MSP2_INAV_BATTERY_CONFIG 0x2005/0x2006 exist).
 * TODO: the payload layout is therefore unconfirmed, so the read answers an
 * empty payload and a write that carries data is rejected. Implement from a
 * source that genuinely defines 32/33 before adding fields.
 */
static void writeEmpty(uint8_t *reply)
{
    (void)reply;
}

static int handleBatteryConfigSetLegacy(const mspPacket_t *request,
                                        uint8_t *reply, int replySize)
{
    (void)reply;
    (void)replySize;
    return request->dataSize == 0 ? 0 : -1;
}

typedef int (*mspFcSizeFn)(const mspPacket_t *request);
typedef int (*mspFcRequestFn)(const mspPacket_t *request, uint8_t *reply,
                              int replySize);
typedef void (*mspFcFillFn)(uint8_t *reply);

typedef struct {
    uint16_t cmd;
    const char *name;
    int16_t fixedSize;          /* payload length, or MSP_FC_SIZE_DYNAMIC */
    mspFcSizeFn sizeFn;         /* used when fixedSize is dynamic */
    mspFcFillFn fillFn;         /* request-independent payload writer */
    mspFcRequestFn requestFn;   /* request-aware writer, owns its size check */
} mspFcCommand_t;

static int sizeModeRanges(const mspPacket_t *request)
{
    (void)request;
    return (int)rcModesUsedConditionCount() * 4;
}

static int sizeServo(const mspPacket_t *request)
{
    (void)request;
    return (int)servoCount() * 2;
}

static int sizeBoxNames(const mspPacket_t *request)
{
    (void)request;
    return boxNamesLength();
}

static int sizeBoxIds(const mspPacket_t *request)
{
    (void)request;
    return RC_MODES_BOX_COUNT;
}

static int sizeBoardInfo(const mspPacket_t *request)
{
    (void)request;
    return boardInfoLength();
}

static int sizePidBank(const mspPacket_t *request)
{
    (void)request;
    return (int)PID_ITEM_COUNT * MSP2_PID_TERM_COUNT;
}

/* One row per command: ids, human-readable name, length and payload writer. */
static const mspFcCommand_t s_commands[] = {
    {MSP_FC_API_VERSION, "MSP_API_VERSION", 3, NULL, writeApiVersion, NULL},
    {MSP_FC_VARIANT, "MSP_FC_VARIANT", 4, NULL, writeVariant, NULL},
    {MSP_FC_VERSION, "MSP_FC_VERSION", 3, NULL, writeFcVersion, NULL},
    {MSP_FC_BOARD_INFO, "MSP_BOARD_INFO", MSP_FC_SIZE_DYNAMIC, sizeBoardInfo,
     writeBoardInfo, NULL},
    {MSP_FC_BUILD_INFO, "MSP_BUILD_INFO", MSP_FC_BUILD_INFO_SIZE, NULL,
     writeBuildInfo, NULL},
    {MSP_FC_NAME, "MSP_NAME", MSP_FC_NAME_SIZE, NULL, writeName, NULL},
    {MSP_FC_SET_NAME, "MSP_SET_NAME", 0, NULL, NULL, handleSetName},
    {MSP_FC_DATAFLASH_SUMMARY, "MSP_DATAFLASH_SUMMARY",
     MSP_FC_DATAFLASH_SUMMARY_SIZE, NULL, writeDataflashSummary, NULL},
    {MSP_FC_BATTERY_CONFIG, "MSP_BATTERY_CONFIG", 0, NULL, writeEmpty, NULL},
    {MSP_FC_SET_BATTERY_CONFIG, "MSP_SET_BATTERY_CONFIG", 0, NULL, NULL,
     handleBatteryConfigSetLegacy},
    {MSP_FC_MODE_RANGES, "MSP_MODE_RANGES", MSP_FC_SIZE_DYNAMIC,
     sizeModeRanges, writeModeRanges, NULL},
    {MSP_FC_SET_MODE_RANGE, "MSP_SET_MODE_RANGE", 0, NULL, NULL,
     handleModeRangeSet},
    {MSP_FC_FEATURE, "MSP_FEATURE", 4, NULL, writeFeature, NULL},
    {MSP_FC_BOARD_ALIGNMENT, "MSP_BOARD_ALIGNMENT", MSP_FC_BOARD_ALIGNMENT_SIZE,
     NULL, writeBoardAlignment, NULL},
    {MSP_FC_SET_BOARD_ALIGNMENT, "MSP_SET_BOARD_ALIGNMENT", 0, NULL, NULL,
     handleBoardAlignmentSet},
    {MSP_FC_CURRENT_METER_CONFIG, "MSP_CURRENT_METER_CONFIG",
     MSP_FC_CURRENT_METER_CONFIG_SIZE, NULL, writeCurrentMeterConfig, NULL},
    {MSP_FC_VTX_CONFIG, "MSP_VTX_CONFIG", MSP_FC_VTX_CONFIG_SIZE, NULL,
     writeVtxConfig, NULL},
    {MSP_FC_ADVANCED_CONFIG, "MSP_ADVANCED_CONFIG", MSP_FC_ADVANCED_CONFIG_SIZE,
     NULL, writeAdvancedConfig, NULL},
    {MSP_FC_SENSOR_ALIGNMENT, "MSP_SENSOR_ALIGNMENT",
     MSP_FC_SENSOR_ALIGNMENT_SIZE, NULL, writeSensorAlignment, NULL},
    {MSP_FC_MIXER, "MSP_MIXER", 1, NULL, writeMixer, NULL},
    {MSP_FC_SET_MIXER, "MSP_SET_MIXER", 0, NULL, NULL, handleMixerSet},
    {MSP_FC_RX_CONFIG, "MSP_RX_CONFIG", MSP_FC_RX_CONFIG_SIZE, NULL,
     writeRxConfig, NULL},
    {MSP_FC_SET_RX_CONFIG, "MSP_SET_RX_CONFIG", 0, NULL, NULL,
     handleRxConfigSet},
    {MSP_FC_ARMING_CONFIG, "MSP_ARMING_CONFIG", MSP_FC_ARMING_CONFIG_SIZE, NULL,
     writeArmingConfig, NULL},
    {MSP_FC_SET_ARMING_CONFIG, "MSP_SET_ARMING_CONFIG", 0, NULL, NULL,
     handleArmingConfigSet},
    {MSP_FC_SENSOR_CONFIG, "MSP_SENSOR_CONFIG", MSP_FC_SENSOR_CONFIG_SIZE, NULL,
     writeSensorConfig, NULL},
    {MSP_FC_SET_SENSOR_CONFIG, "MSP_SET_SENSOR_CONFIG", 0, NULL, NULL,
     handleSensorConfigSet},
    {MSP_FC_STATUS, "MSP_STATUS", 11, NULL, writeStatus, NULL},
    {MSP_FC_ACTIVEBOXES, "MSP_ACTIVEBOXES", MSP_FC_ACTIVEBOXES_SIZE, NULL,
     writeActiveBoxes, NULL},
    {MSP_FC_SENSOR_STATUS, "MSP_SENSOR_STATUS", MSP_FC_SENSOR_STATUS_SIZE, NULL,
     writeSensorStatus, NULL},
    {MSP_FC_RAW_IMU, "MSP_RAW_IMU", 18, NULL, writeRawImu, NULL},
    {MSP_FC_SERVO, "MSP_SERVO", MSP_FC_SIZE_DYNAMIC, sizeServo, writeServo,
     NULL},
    {MSP_FC_MOTOR, "MSP_MOTOR", MSP_FC_MOTOR_COUNT * 2, NULL, writeMotor,
     NULL},
    {MSP_FC_RC, "MSP_RC", MSP_FC_RC_CHANNELS * 2 + 1, NULL, writeRc, NULL},
    {MSP_FC_RAW_GPS, "MSP_RAW_GPS", MSP_FC_RAW_GPS_SIZE, NULL, writeRawGps,
     NULL},
    {MSP_FC_COMP_GPS, "MSP_COMP_GPS", MSP_FC_COMP_GPS_SIZE, NULL, writeCompGps,
     NULL},
    {MSP_FC_ATTITUDE, "MSP_ATTITUDE", 6, NULL, writeAttitude, NULL},
    {MSP_FC_ALTITUDE, "MSP_ALTITUDE", MSP_FC_ALTITUDE_SIZE, NULL,
     writeAltitude, NULL},
    {MSP_FC_ANALOG, "MSP_ANALOG", 6, NULL, writeAnalog, NULL},
    {MSP_FC_BOXNAMES, "MSP_BOXNAMES", MSP_FC_SIZE_DYNAMIC, sizeBoxNames,
     writeBoxNames, NULL},
    {MSP_FC_BOXIDS, "MSP_BOXIDS", MSP_FC_SIZE_DYNAMIC, sizeBoxIds, writeBoxIds,
     NULL},
    {MSP_FC_SERVO_CONFIGURATIONS, "MSP_SERVO_CONFIGURATIONS",
     MSP_FC_SERVO_CONFIG_COUNT * MSP_FC_SERVO_CONFIG_SIZE, NULL,
     writeServoConfigurations, NULL},
    {MSP_FC_STATUS_EX, "MSP_STATUS_EX", MSP_FC_STATUS_EX_SIZE, NULL,
     writeStatusEx, NULL},
    {MSP_FC_UID, "MSP_UID", 12, NULL, writeUid, NULL},
    {MSP_FC_SET_SERVO_CONFIGURATION, "MSP_SET_SERVO_CONFIGURATION", 0, NULL,
     NULL, handleServoConfigurationSet},
    {MSP_FC_EEPROM_WRITE, "MSP_EEPROM_WRITE", 0, NULL, NULL,
     handleEepromWrite},
    {MSP2_COMMON_SETTING, "MSP2_COMMON_SETTING", 0, NULL, NULL,
     handleSettingRead},
    {MSP2_COMMON_SET_SETTING, "MSP2_COMMON_SET_SETTING", 0, NULL, NULL,
     handleSettingWrite},
    {MSP2_COMMON_SETTING_INFO, "MSP2_COMMON_SETTING_INFO", 0, NULL, NULL,
     handleSettingInfo},
    {MSP2_COMMON_PG_LIST, "MSP2_COMMON_PG_LIST", 0, NULL, NULL, handlePgList},
    {MSP2_INAV_ANALOG, "MSP2_INAV_ANALOG", MSP_FC_INAV_ANALOG_SIZE, NULL,
     writeInavAnalog, NULL},
    {MSP2_INAV_STATUS, "MSP2_INAV_STATUS", MSP_FC_INAV_STATUS_SIZE, NULL,
     writeInavStatus, NULL},
    {MSP2_INAV_MISC, "MSP2_INAV_MISC", MSP_FC_INAV_MISC_SIZE, NULL,
     writeInavMisc, NULL},
    {MSP2_INAV_SET_MISC, "MSP2_INAV_SET_MISC", 0, NULL, NULL,
     handleInavMiscSet},
    {MSP2_INAV_BATTERY_CONFIG, "MSP2_INAV_BATTERY_CONFIG",
     MSP_FC_INAV_BATTERY_CONFIG_SIZE, NULL, writeInavBatteryConfig, NULL},
    {MSP2_INAV_SET_BATTERY_CONFIG, "MSP2_INAV_SET_BATTERY_CONFIG", 0, NULL,
     NULL, handleInavBatteryConfigSet},
    {MSP2_INAV_RATE_PROFILE, "MSP2_INAV_RATE_PROFILE", MSP_FC_RATE_PROFILE_SIZE,
     NULL, writeRateProfile, NULL},
    {MSP2_INAV_SET_RATE_PROFILE, "MSP2_INAV_SET_RATE_PROFILE", 0, NULL, NULL,
     handleRateProfileSet},
    {MSP2_INAV_AIR_SPEED, "MSP2_INAV_AIR_SPEED", MSP_FC_AIR_SPEED_SIZE, NULL,
     writeAirSpeed, NULL},
    {MSP2_INAV_OUTPUT_MAPPING, "MSP2_INAV_OUTPUT_MAPPING",
     MSP_FC_OUTPUT_MAPPING_COUNT, NULL, writeOutputMapping, NULL},
    {MSP2_INAV_MIXER, "MSP2_INAV_MIXER", MSP_FC_INAV_MIXER_SIZE, NULL,
     writeInavMixer, NULL},
    {MSP2_PID, "MSP2_PID", MSP_FC_SIZE_DYNAMIC, sizePidBank, writePidBank,
     NULL},
    {MSP2_INAV_SAFEHOME, "MSP2_INAV_SAFEHOME", 0, NULL, NULL, handleSafeHome},
    {MSP2_INAV_MISC2, "MSP2_INAV_MISC2", MSP_FC_INAV_MISC2_SIZE, NULL,
     writeInavMisc2, NULL},
};

static const mspFcCommand_t *findCommand(uint16_t cmd)
{
    for (size_t i = 0; i < sizeof(s_commands) / sizeof(s_commands[0]); i++) {
        if (s_commands[i].cmd == cmd) {
            return &s_commands[i];
        }
    }
    return NULL;
}

const char *mspFcCommandName(uint16_t cmd)
{
    const mspFcCommand_t *entry = findCommand(cmd);

    return entry != NULL ? entry->name : NULL;
}

uint16_t mspFcCommandCount(void)
{
    return (uint16_t)(sizeof(s_commands) / sizeof(s_commands[0]));
}

uint16_t mspFcCommandIdAt(uint16_t index)
{
    if (index >= mspFcCommandCount()) {
        return MSP_FC_COMMAND_NONE;
    }
    return s_commands[index].cmd;
}

bool mspFcHandle(const mspPacket_t *request, uint8_t *reply, int replySize,
                 int *replyLen)
{
    const mspFcCommand_t *entry;
    int size;

    if (replyLen == NULL) {
        return false;
    }
    *replyLen = 0;
    if (request == NULL || reply == NULL || replySize <= 0) {
        return false;
    }

    entry = findCommand(request->cmd);
    if (entry == NULL) {
        return false;
    }

    if (entry->requestFn != NULL) {
        int written = entry->requestFn(request, reply, replySize);

        if (written < 0) {
            return false;
        }
        *replyLen = written;
        return true;
    }

    size = entry->fixedSize >= 0 ? entry->fixedSize
                                 : (entry->sizeFn != NULL
                                        ? entry->sizeFn(request)
                                        : -1);
    if (size < 0 || size > replySize) {
        return false;
    }
    entry->fillFn(reply);
    *replyLen = size;
    return true;
}

__attribute__((weak)) bool mspFcSnapshotPidBank(pidBank_t *out)
{
    (void)out;
    return false;
}
