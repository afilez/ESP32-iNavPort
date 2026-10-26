#pragma once

#include <stdint.h>

#include "mocks/float_ref.h"

static inline double fixedRefQ15(int16_t v)
{
    return floatRefQ15(v);
}

static inline double fixedRefQ16(int32_t v)
{
    return floatRefQ16(v);
}

static inline double fixedRefQ30(int32_t v)
{
    return floatRefQ30(v);
}

static inline double fixedRefRound(double v)
{
    return floatRefRound(v);
}

static inline double fixedRefClamp(double v, double lo, double hi)
{
    return floatRefClamp(v, lo, hi);
}
