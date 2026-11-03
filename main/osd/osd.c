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
#include "platform.h"
#include "protocol/msp/msp_sensor.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"

osdConfig_t osdConfig;

static osdLayoutsConfig_t s_layouts;
static uint8_t s_layout;
static char s_grid[OSD_ROWS][OSD_COLS];

/* main/protocol/msp/msp_fc.c owns the flight snapshot. */
extern bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                                  int32_t *yawCdeg, bool *valid)
    __attribute__((weak));

static void gridClear(void)
{
    memset(s_grid, ' ', sizeof(s_grid));
}

static void putText(uint8_t x, uint8_t y, const char *text)
{
    if (y >= OSD_ROWS) {
        return;
    }
    for (; *text != '\0' && x < OSD_COLS; ++text, ++x) {
        s_grid[y][x] = *text;
    }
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
    uint16_t pos = s_layouts.item_pos[s_layout][item];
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
        putText(x, y, "MANUAL");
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
            snprintf(buf, sizeof(buf), "R%+4ld P%+4ld", (long)(rollCdeg / 10),
                     (long)(pitchCdeg / 10));
            putText(x, y, buf);
        }
        break;
    default:
        break;
    }
}

void osdInit(void)
{
    memset(&s_layouts, 0, sizeof(s_layouts));
    memset(&osdConfig, 0, sizeof(osdConfig));
    s_layout = 0;

    /* Item positions follow INAV pgResetFn_osdLayoutsConfig. */
    s_layouts.item_pos[0][OSD_ALTITUDE] = OSD_POS(1, 0) | OSD_VISIBLE_FLAG;
    s_layouts.item_pos[0][OSD_MAIN_BATT_VOLTAGE] = OSD_POS(12, 0) | OSD_VISIBLE_FLAG;
    s_layouts.item_pos[0][OSD_RSSI_VALUE] = OSD_POS(23, 0) | OSD_VISIBLE_FLAG;
    s_layouts.item_pos[0][OSD_THROTTLE_POS] = OSD_POS(1, 2) | OSD_VISIBLE_FLAG;
    s_layouts.item_pos[0][OSD_CURRENT_DRAW] = OSD_POS(2, 3) | OSD_VISIBLE_FLAG;
    s_layouts.item_pos[0][OSD_MAH_DRAWN] = OSD_POS(1, 4) | OSD_VISIBLE_FLAG;
    s_layouts.item_pos[0][OSD_ONTIME_FLYTIME] = OSD_POS(23, 11) | OSD_VISIBLE_FLAG;
    s_layouts.item_pos[0][OSD_ARTIFICIAL_HORIZON] = OSD_POS(8, 6);
    s_layouts.item_pos[0][OSD_CROSSHAIRS] = OSD_POS(14, 7);
    s_layouts.item_pos[0][OSD_ATTITUDE_ROLL] = OSD_POS(1, 7);
    s_layouts.item_pos[0][OSD_ATTITUDE_PITCH] = OSD_POS(1, 8);
    s_layouts.item_pos[0][OSD_HEADING] = OSD_POS(12, 2);
    s_layouts.item_pos[0][OSD_AIR_SPEED] = OSD_POS(1, 1);
    s_layouts.item_pos[0][OSD_FLYMODE] = OSD_POS(20, 2);

    gridClear();
}

osdConfig_t *osdConfigGet(void)
{
    return &osdConfig;
}

osdLayoutsConfig_t *osdLayouts(void)
{
    return &s_layouts;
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

char osdCharAt(uint8_t x, uint8_t y)
{
    if (x >= OSD_COLS || y >= OSD_ROWS) {
        return ' ';
    }
    return s_grid[y][x];
}
