#include "mag.h"
#include <stddef.h>

#include "hmc5883l.h"
#include "platform.h"
#include "qmc5883l.h"

static magType_t s_type = MAG_NONE;
static uint32_t s_errors;

bool magInit(void)
{
    if (qmc5883lInit()) {
        s_type = MAG_QMC5883L;
        return true;
    }
    if (hmc5883lInit()) {
        s_type = MAG_HMC5883L;
        return true;
    }
    s_type = MAG_NONE;
    s_errors++;
    return false;
}

magType_t magGetType(void)
{
    return s_type;
}

bool magRead(magSample_t *out)
{
    int16_t mx = 0;
    int16_t my = 0;
    int16_t mz = 0;
    bool ok;

    if (out == NULL) {
        return false;
    }
    if (s_type == MAG_QMC5883L) {
        ok = qmc5883lRead(&mx, &my, &mz);
    } else if (s_type == MAG_HMC5883L) {
        ok = hmc5883lRead(&mx, &my, &mz);
    } else {
        return false;
    }
    if (!ok) {
        s_errors++;
        return false;
    }
    out->mx = mx;
    out->my = my;
    out->mz = mz;
    out->timestampMs = platformMillis();
    return true;
}

uint32_t magErrorCount(void)
{
    return s_errors;
}
