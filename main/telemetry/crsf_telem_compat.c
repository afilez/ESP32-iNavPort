/* Cold float boundary for crsfTelemProcess() (tests/cold consumers). */
#include "crsf_telem.h"

void crsfTelemProcess(uint32_t nowMs, const attitudeSnapshot_t *att,
                      const gnssFix_t *fix, bool linkUp, float airspeedKmh)
{
    uint16_t x10;

    if (airspeedKmh <= 0.0f) {
        x10 = 0;
    } else if (airspeedKmh * 10.0f >= 65535.0f) {
        x10 = 0xFFFF;
    } else {
        x10 = (uint16_t)(airspeedKmh * 10.0f + 0.5f);
    }
    crsfTelemProcessX10(nowMs, att, fix, linkUp, x10);
}
