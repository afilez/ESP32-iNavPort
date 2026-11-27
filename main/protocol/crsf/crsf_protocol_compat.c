/* Cold float boundary for crsfBuildAirspeedFrame() (tests/cold consumers). */
#include "crsf_protocol.h"

int crsfBuildAirspeedFrame(uint8_t address, float airspeedKmh,
                           uint8_t *out, size_t outSize)
{
    uint16_t scaled = 0;

    if (airspeedKmh > 0.0f) {
        float x10 = airspeedKmh * 10.0f + 0.5f;

        if (x10 >= 65535.0f) {
            scaled = 0xFFFF;
        } else {
            scaled = (uint16_t)x10;
        }
    }
    return crsfBuildAirspeedFrameX10(address, scaled, out, outSize);
}
