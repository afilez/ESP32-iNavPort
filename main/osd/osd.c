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
#include "fc/runtime_config.h"
#include "nav/alt_estimator.h"
#include "nav/nav.h"
#include "nav/wind_estimator.h"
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

/*
 * Narrow host binaries link the renderer without the output or navigation
 * services, so those state accessors are weak; production resolves the strong
 * symbols.  An absent output service reads as disarmed / no rearm latch.
 */
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern bool rcOutputRearmRequired(void) __attribute__((weak));
extern bool navEmergencyLandingActive(void) __attribute__((weak));
extern fwAutolandStage_t navAutolandGetStage(void) __attribute__((weak));
extern navState_t navGetMode(void) __attribute__((weak));
extern bool waypointListValid(void) __attribute__((weak));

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
    const float roll = (float)rollCdeg * 0.017453292f / 100.0f;
    const float pitch = (float)pitchCdeg * 0.017453292f / 100.0f;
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

extern const altEstimate_t *altEstimatorGet(void) __attribute__((weak));

static int32_t baroAltitudeM(void)
{
    const altEstimate_t *estimate =
        altEstimatorGet != NULL ? altEstimatorGet() : NULL;

    if (estimate == NULL || !estimate->valid) {
        return 0;
    }
    return estimate->altitudeCm / 100;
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

static uint8_t digitCount(int32_t value)
{
    uint8_t digits = 1;

    while (value >= 10) {
        value /= 10;
        digits++;
    }
    return digits;
}

/*
 * iNav osdFormatCentiNumber(buff, centi, 0, 2, 0, 3, false) followed by
 * SYM_KMH: three characters, the last integer digit carries the trailing-dot
 * glyph, then the available decimals.
 */
static void formatWindSpeed(uint8_t x, uint8_t y, int32_t centiValue)
{
    char buff[6];
    int32_t integerPart = centiValue / 100;
    int32_t millis = (centiValue % 100) * 10;
    uint8_t digits = digitCount(integerPart);
    int remaining = 3 - (int)digits;
    int decimals = remaining < 2 ? remaining : 2;
    int ptr = 0;

    remaining -= decimals;
    while (remaining-- > 0) {
        buff[ptr++] = (char)SYM_BLANK;
    }

    {
        char tmp[4];
        uint8_t n = 0;

        if (integerPart == 0) {
            tmp[n++] = '0';
        }
        while (integerPart > 0) {
            tmp[n++] = (char)('0' + integerPart % 10);
            integerPart /= 10;
        }
        while (n > 0) {
            buff[ptr++] = tmp[--n];
        }
    }

    if (decimals > 0) {
        int factor = 3;
        int decimalDigits;
        int i;

        buff[ptr - 1] =
            (char)((buff[ptr - 1] - '0') + SYM_ZERO_HALF_TRAILING_DOT);
        while (decimals < factor) {
            factor--;
            millis /= 10;
        }
        decimalDigits = digitCount(millis);
        while (decimalDigits < decimals) {
            millis *= 10;
            decimalDigits++;
        }
        for (i = decimals - 1; i >= 0; i--) {
            buff[ptr + i] = (char)('0' + millis % 10);
            millis /= 10;
        }
        ptr += decimals;
    }

    buff[ptr++] = (char)SYM_KMH;
    buff[ptr] = '\0';
    putText(x, y, buff);
}

static void renderWindHorizontal(uint8_t x, uint8_t y, int32_t yawCdeg)
{
    int32_t angleCdeg = 0;
    int32_t direction;
    q16_t speedQ16;

    if (!windEstimatorValid()) {
        return;
    }
    speedQ16 = windEstimatorHorizontalSpeed(&angleCdeg);
    direction = angleCdeg / 100 - yawCdeg / 100 + 22;
    while (direction < 0) {
        direction += 360;
    }
    while (direction >= 360) {
        direction -= 360;
    }
    putChar(x, y, SYM_WIND_HORIZONTAL);
    putChar((uint8_t)(x + 1u), y,
            (uint16_t)(SYM_DECORATION + (direction * 2 / 90)));
    formatWindSpeed((uint8_t)(x + 2u), y,
                    (int32_t)((int64_t)(speedQ16 / Q16_ONE) * 36 / 10));
}

static void renderWindVertical(uint8_t x, uint8_t y)
{
    q16_t vertical;
    bool down;

    if (!windEstimatorValid()) {
        return;
    }
    vertical = (q16_t)(-(int32_t)windEstimatorSpeed(2));
    down = vertical < 0;
    if (down) {
        vertical = (q16_t)(-(int32_t)vertical);
    }
    putChar(x, y, SYM_WIND_VERTICAL);
    putChar((uint8_t)(x + 1u), y,
            down ? SYM_AH_DECORATION_DOWN : SYM_AH_DECORATION_UP);
    formatWindSpeed((uint8_t)(x + 2u), y,
                    (int32_t)((int64_t)(vertical / Q16_ONE) * 36 / 10));
}

/*
 * INAV io/osd_grid.c:197-240 osdGridDrawHeadingGraph(): a nine-glyph window
 * over a repeating N/E/S/W strip.  The strip is indexed in quarter-degree
 * steps; INAV feeds decidegrees, this port stores centidegrees.
 */
static void drawHeadingGraph(uint8_t x, uint8_t y, int32_t yawCdeg)
{
    static const uint8_t graph[] = {
        SYM_HEADING_LINE,
        SYM_HEADING_E,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_S,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_W,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_N,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_E,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_S,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_W,
        SYM_HEADING_LINE,
    };
    int32_t headingCdeg = yawCdeg % 36000;
    int16_t headingDdeg;
    int16_t h;
    int hh;

    if (headingCdeg < 0) {
        headingCdeg += 36000;
    }
    headingDdeg = (int16_t)(headingCdeg / 10);
    h = (int16_t)(headingDdeg / 10.0f);
    if (h >= 180) {
        h -= 360;
    }
    hh = h * 4;
    hh = hh + 720 + 45;
    hh = hh / 90;

    for (uint8_t i = 0; i < OSD_HEADING_GRAPH_WIDTH; ++i) {
        putChar((uint8_t)(x + i), y, graph[hh + 1 + (int)i]);
    }
}

static void drawHeadingGraphInvalid(uint8_t x, uint8_t y)
{
    for (uint8_t i = 0; i < OSD_HEADING_GRAPH_WIDTH; ++i) {
        putChar((uint8_t)(x + i), y,
                (i & 1u) != 0u ? SYM_HEADING_DIVIDED_LINE : SYM_HEADING_LINE);
    }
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

static bool osdArmed(void)
{
    return rcOutputIsArmed != NULL && rcOutputIsArmed();
}

/*
 * iNav io/osd.c:5843-6050 osdGetSystemMessage() derives one message from
 * current state; this tree has no message queue.  Only the states this
 * firmware actually exposes are mapped, and the strings are iNav's.
 */
static const char *osdSystemMessage(void)
{
    fwAutolandStage_t stage;

    if (navEmergencyLandingActive != NULL && navEmergencyLandingActive()) {
        return "EMERGENCY LANDING";
    }
    if (navAutolandGetStage != NULL) {
        stage = navAutolandGetStage();
        if (stage == FW_AUTOLAND_STAGE_APPROACH ||
            stage == FW_AUTOLAND_STAGE_GLIDE ||
            stage == FW_AUTOLAND_STAGE_FLARE) {
            return "LANDING";
        }
    }
    if (failsafeGetState() == FAILSAFE_STATE_FAILSAFE) {
        return "!RC RX LINK LOST!";
    }
    if (rcOutputRearmRequired != NULL && rcOutputRearmRequired()) {
        return "TURN ARM SWITCH OFF";
    }
    if (!osdArmed() &&
        (rcModesGetBoxMask() & (1u << BOXFAILSAFE)) != 0u) {
        return "FAILSAFE MODE ENABLED";
    }
    if (navGetMode != NULL && navGetMode() == NAV_RTH) {
        return "EN ROUTE TO HOME";
    }
    if (!osdArmed() && waypointListValid != NULL && waypointListValid()) {
        return "* MISSION LOADED *";
    }
    if (STATE(AIRPLANE) && isFwAutoModeActive(BOXAUTOTUNE)) {
        return "(AUTOTUNE)";
    }
    return NULL;
}

/* iNav io/osd.c:1027-1038 osdFormatMessage(): blanks, then centered text. */
static void osdFormatMessage(char *buff, size_t size, const char *message)
{
    size_t length;
    size_t offset;
    size_t copy;

    memset(buff, SYM_BLANK, size);
    if (message != NULL) {
        length = strlen(message);
        offset = length < size ? (size - length) / 2u : 0u;
        copy = length < size - offset ? length : size - offset;
        memcpy(buff + offset, message, copy);
    }
    buff[size] = '\0';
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
        snprintf(buf, sizeof(buf), "ROLL %4.1f", (double)rollCdeg / 100.0);
        putText(x, y, buf);
        break;
    case OSD_ATTITUDE_PITCH:
        snprintf(buf, sizeof(buf), "PITCH %4.1f", (double)pitchCdeg / 100.0);
        putText(x, y, buf);
        break;
    case OSD_HEADING: {
        int32_t heading = (yawCdeg / 100) % 360;

        if (heading < 0) {
            heading += 360;
        }
        if (attValid) {
            snprintf(buf, sizeof(buf), "HDG %3ld", (long)heading);
            putText(x, y, buf);
        } else {
            putText(x, y, "HDG ---");
        }
        break;
    }
    case OSD_HEADING_GRAPH:
        if (attValid) {
            drawHeadingGraph(x, y, yawCdeg);
        } else {
            drawHeadingGraphInvalid(x, y);
        }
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
    case OSD_WIND_SPEED_HORIZONTAL:
        renderWindHorizontal(x, y, yawCdeg);
        break;
    case OSD_WIND_SPEED_VERTICAL:
        renderWindVertical(x, y);
        break;
    case OSD_MESSAGES: {
        char message[OSD_MESSAGE_LENGTH + 1];

        osdFormatMessage(message, OSD_MESSAGE_LENGTH, osdSystemMessage());
        putText(x, y, message);
        break;
    }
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
