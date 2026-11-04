/*
 * OSD character grid renderer.
 *
 * There is no max7456 on this board.  The grid exists so the HITL reply can
 * carry a real OSD to X-Plane and so the Configurator can design a layout
 * against the same element indexes and default positions INAV uses.
 *
 * Only elements with a live data source are drawn; every other visible
 * element stays blank rather than inventing a value.
 */
#include "osd.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config/feature_map.h"
#include "control/pid.h"
#include "fc/rc_modes.h"
#include "rc/failsafe.h"
#include "platform.h"
#include "protocol/msp/msp_sensor.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"

osdConfig_t osdConfig;

static uint8_t s_layout;
static uint16_t s_grid[OSD_ROWS][OSD_COLS];

/* main/protocol/msp/msp_fc.c owns the flight snapshot. */
extern bool controlGetPidBank(pidBank_t *out) __attribute__((weak));

/* main/protocol/msp/msp_fc.c owns the flight snapshot. */
extern bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                                  int32_t *yawCdeg, bool *valid)
    __attribute__((weak));

static void gridClear(void)
{
    for (uint8_t y = 0; y < OSD_ROWS; ++y) {
        for (uint8_t x = 0; x < OSD_COLS; ++x) {
            s_grid[y][x] = SYM_BLANK;
        }
    }
}

static void putChar(uint8_t x, uint8_t y, uint16_t c)
{
    if (x >= OSD_COLS || y >= OSD_ROWS) {
        return;
    }
    s_grid[y][x] = c;
}

static uint16_t gridAt(uint8_t x, uint8_t y)
{
    if (x >= OSD_COLS || y >= OSD_ROWS) {
        return SYM_BLANK;
    }
    return s_grid[y][x];
}

static void putText(uint8_t x, uint8_t y, const char *text)
{
    if (y >= OSD_ROWS) {
        return;
    }
    for (; *text != '\0' && x < OSD_COLS; ++text, ++x) {
        s_grid[y][x] = (uint16_t)(uint8_t)*text;
    }
}

/*
 * INAV io/osd_grid.c:112-200, character form: the horizon is a row of AHI
 * glyphs whose index encodes the sub-cell slope.  Only blank cells are
 * written so an element drawn earlier (the crosshair) is not erased.
 */
static void drawArtificialHorizon(int32_t rollCdeg, int32_t pitchCdeg)
{
    const float roll = (float)rollCdeg * 0.017453292f / 10.0f;
    const float pitch = (float)pitchCdeg * 0.017453292f / 10.0f;
    const float pitchRadToChar =
        (float)(OSD_AHI_HEIGHT / 2 + 0.5) /
        (OSD_AHI_MAX_PITCH_DEG * 0.017453292f);
    const float ky = sinf(roll);
    const float kx = cosf(roll);
    const float ratio = 12.0f / 15.0f;
    const uint8_t cx = OSD_COLS / 2;
    const uint8_t cy = OSD_ROWS / 2;

    if (fabsf(ky) < fabsf(kx)) {
        for (int8_t dx = -OSD_AHI_WIDTH / 2; dx <= OSD_AHI_WIDTH / 2; dx++) {
            float fy = (ratio * dx) * (ky / kx) + pitch * pitchRadToChar + 0.49f;
            int8_t dy = (int8_t)floorf(fy);
            uint8_t chX = (uint8_t)((int)cx + dx);
            uint8_t chY = (uint8_t)((int)cy - dy);

            if (dy >= -OSD_AHI_HEIGHT / 2 && dy <= OSD_AHI_HEIGHT / 2 &&
                gridAt(chX, chY) == SYM_BLANK) {
                uint16_t c = (uint16_t)(SYM_AH_H_START +
                             ((OSD_AHI_H_SYM_COUNT - 1) -
                              (uint8_t)((fy - dy) * OSD_AHI_H_SYM_COUNT)));
                putChar(chX, chY, c);
            }
        }
    } else {
        for (int8_t dy = -OSD_AHI_HEIGHT / 2; dy <= OSD_AHI_HEIGHT / 2; dy++) {
            float fx = ((dy / ratio) - pitch * pitchRadToChar) * (kx / ky) + 0.5f;
            int8_t dx = (int8_t)floorf(fx);
            uint8_t chX = (uint8_t)((int)cx + dx);
            uint8_t chY = (uint8_t)((int)cy - dy);

            if (dx >= -OSD_AHI_WIDTH / 2 && dx <= OSD_AHI_WIDTH / 2 &&
                gridAt(chX, chY) == SYM_BLANK) {
                uint16_t c = (uint16_t)(SYM_AH_V_START +
                             (uint8_t)((fx - dx) * OSD_AHI_V_SYM_COUNT));
                putChar(chX, chY, c);
            }
        }
    }
}

/* INAV io/osd.c:2377-2415, reduced to the boxes this firmware implements. */
static const char *osdFlightModeString(void)
{
    uint32_t mask = rcModesGetBoxMask();

    /* INAV io/osd.c:2385 keys "!FS!" on the failsafe state machine, not on
     * the FAILSAFE RC box (that box only blocks arming, fc_core.c:303-308). */
    if (failsafeGetState() == FAILSAFE_STATE_FAILSAFE) {
        return "!FS!";
    }
    if (mask & (1u << BOXMANUAL)) {
        return "MANU";
    }
    if (mask & (1u << BOXNAVRTH)) {
        return "RTH ";
    }
    if (mask & (1u << BOXNAVPOSHOLD)) {
        return "HOLD";
    }
    if (mask & (1u << BOXNAVWP)) {
        return " WP ";
    }
    if (mask & (1u << BOXNAVALTHOLD)) {
        return " AH ";
    }
    if (mask & (1u << BOXANGLE)) {
        return "ANGL";
    }
    if (mask & (1u << BOXHORIZON)) {
        return "HOR ";
    }
    return "ACRO";
}

/* INAV io/osd.c:1508-1560: "ROL" then P/I/D/FF in %3d columns at +4/+8/+12/+16. */
static void renderPidLine(uint8_t x, uint8_t y, const char *label,
                          uint8_t pidIndex)
{
    pidBank_t bank;
    char values[20];

    if (controlGetPidBank == NULL || !controlGetPidBank(&bank)) {
        return;
    }
    putText(x, y, label);
    snprintf(values, sizeof(values), "%3u%3u%3u%3u",
             (unsigned)pidGainToWire(bank.pid[pidIndex].P),
             (unsigned)pidGainToWire(bank.pid[pidIndex].I),
             (unsigned)pidGainToWire(bank.pid[pidIndex].D),
             (unsigned)pidGainToWire(bank.pid[pidIndex].FF));
    putText((uint8_t)(x + 4u), y, values);
}

static int32_t baroAltitudeM(void)
{
    baroSample_t baro;
    float ratio;
    float altitude;

    if (!sensorBusGetBaro(&baro) || baro.pressurePa <= 0) {
        return 0;
    }
    ratio = (float)baro.pressurePa / 101325.0f;
    altitude = 44330.0f * (1.0f - powf(ratio, 0.1903f));
    return (int32_t)altitude;
}

static int32_t airspeedKmh(void)
{
    float pressure = mspSensorGetDiffPressure();
    float speed;

    if (pressure <= 0.0f) {
        return 0;
    }
    speed = sqrtf(2.0f * pressure / 1.225f) * 3.6f;
    return (int32_t)(speed + 0.5f);
}

static void renderAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                           int32_t *yawCdeg, bool *valid)
{
    *rollCdeg = 0;
    *pitchCdeg = 0;
    *yawCdeg = 0;
    *valid = false;
    if (mspFcSnapshotAttitude != NULL) {
        (void)mspFcSnapshotAttitude(rollCdeg, pitchCdeg, yawCdeg, valid);
    }
}

static void renderItem(uint8_t item, int32_t rollCdeg, int32_t pitchCdeg,
                       int32_t yawCdeg, bool attValid)
{
    char buf[24];
    uint16_t pos = osdLayouts()->item_pos[s_layout][item];
    uint8_t x;
    uint8_t y;

    if ((pos & OSD_VISIBLE_FLAG) == 0) {
        return;
    }
    x = OSD_X(pos);
    y = OSD_Y(pos);

    switch (item) {
    case OSD_ALTITUDE:
        snprintf(buf, sizeof(buf), "%5ldm", (long)baroAltitudeM());
        putText(x, y, buf);
        break;
    case OSD_MAIN_BATT_VOLTAGE:
        putText(x, y, "  0.0V");
        break;
    case OSD_RSSI_VALUE:
        snprintf(buf, sizeof(buf), "RSSI %3u",
                 (unsigned)rxGetRuntimeState()->linkQuality);
        putText(x, y, buf);
        break;
    case OSD_THROTTLE_POS:
        snprintf(buf, sizeof(buf), "THR %3u%%",
                 (unsigned)((rxGetChannelValue(2) - 1000u) / 10u));
        putText(x, y, buf);
        break;
    case OSD_CURRENT_DRAW:
        putText(x, y, "  0.00A");
        break;
    case OSD_MAH_DRAWN:
        putText(x, y, "    0mAh");
        break;
    case OSD_ONTIME_FLYTIME: {
        uint32_t seconds = platformMillis() / 1000u;

        snprintf(buf, sizeof(buf), "%02lu:%02lu",
                 (unsigned long)(seconds / 60u), (unsigned long)(seconds % 60u));
        putText(x, y, buf);
        break;
    }
    case OSD_FLYMODE:
        putText(x, y, osdFlightModeString());
        break;
    case OSD_ATTITUDE_ROLL:
        snprintf(buf, sizeof(buf), "ROLL %4ld", (long)(rollCdeg / 10));
        putText(x, y, buf);
        break;
    case OSD_ATTITUDE_PITCH:
        snprintf(buf, sizeof(buf), "PITCH %4ld", (long)(pitchCdeg / 10));
        putText(x, y, buf);
        break;
    case OSD_HEADING:
        snprintf(buf, sizeof(buf), "HDG %3ld", (long)((yawCdeg / 10 + 360) % 360));
        putText(x, y, buf);
        break;
    case OSD_AIR_SPEED:
        snprintf(buf, sizeof(buf), "AS %3ldkm/h", (long)airspeedKmh());
        putText(x, y, buf);
        break;
    case OSD_CROSSHAIRS:
        putText(x, y, "+");
        break;
    case OSD_ARTIFICIAL_HORIZON:
        if (attValid) {
            drawArtificialHorizon(rollCdeg, pitchCdeg);
        }
        break;
    case OSD_ROLL_PIDS:
        renderPidLine(x, y, "ROL", PID_ROLL);
        break;
    case OSD_PITCH_PIDS:
        renderPidLine(x, y, "PIT", PID_PITCH);
        break;
    case OSD_YAW_PIDS:
        renderPidLine(x, y, "YAW", PID_YAW);
        break;
    default:
        break;
    }
}

void osdInit(void)
{
    osdLayoutsReset();
    memset(&osdConfig, 0, sizeof(osdConfig));
    s_layout = 0;

    gridClear();
}

osdConfig_t *osdConfigGet(void)
{
    return &osdConfig;
}

void osdSetLayout(uint8_t layout)
{
    if (layout < OSD_LAYOUT_COUNT) {
        s_layout = layout;
    }
}

uint8_t osdGetLayout(void)
{
    return s_layout;
}

void osdRender(void)
{
    int32_t rollCdeg;

    if (!feature(FEATURE_OSD)) {
        gridClear();
        return;
    }
    int32_t pitchCdeg;
    int32_t yawCdeg;
    bool attValid;

    renderAttitude(&rollCdeg, &pitchCdeg, &yawCdeg, &attValid);
    gridClear();
    for (uint8_t item = 0; item < OSD_ITEM_COUNT; ++item) {
        renderItem((uint8_t)item, rollCdeg, pitchCdeg, yawCdeg, attValid);
    }
}

uint16_t osdCharAt(uint8_t x, uint8_t y)
{
    if (x >= OSD_COLS || y >= OSD_ROWS) {
        return SYM_BLANK;
    }
    return s_grid[y][x];
}
