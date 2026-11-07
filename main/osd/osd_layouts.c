/*
 * OSD layout table and its PG storage block.
 *
 * The table lives here rather than in osd.c (the renderer) so the PG and
 * storage layers can reset and persist a layout without pulling the renderer
 * and its sensor/rx dependencies into every build that links config/pg.c.
 * Positions follow INAV pgResetFn_osdLayoutsConfig; nothing here invents a
 * value.  The struct is 4 layouts x OSD_ITEM_COUNT uint16 positions.
 */
#include "osd.h"

#include <string.h>

static osdLayoutsConfig_t s_layouts;

osdLayoutsConfig_t *osdLayouts(void)
{
    return &s_layouts;
}

void osdLayoutsReset(void)
{
    memset(&s_layouts, 0, sizeof(s_layouts));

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
    s_layouts.item_pos[0][OSD_MESSAGES] = OSD_POS(1, 13) | OSD_VISIBLE_FLAG;

    /* iNav io/osd.c:4269-4272 copies every layout-0 position into the other
     * layouts with the visible bit cleared, so a preview never aliases. */
    for (uint8_t layout = 1; layout < OSD_LAYOUT_COUNT; ++layout) {
        for (uint8_t item = 0; item < OSD_ITEM_COUNT; ++item) {
            s_layouts.item_pos[layout][item] =
                s_layouts.item_pos[0][item] & (uint16_t)~OSD_VISIBLE_FLAG;
        }
    }
}

size_t osdLayoutsStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < sizeof(s_layouts)) {
        return 0;
    }
    memcpy(out, &s_layouts, sizeof(s_layouts));
    return sizeof(s_layouts);
}

bool osdLayoutsStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != sizeof(s_layouts)) {
        osdLayoutsReset();
        return false;
    }
    memcpy(&s_layouts, in, sizeof(s_layouts));
    return true;
}
