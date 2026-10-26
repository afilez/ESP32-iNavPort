/*
 * C4 - magnetometer calibration and mounting implementation.
 *
 * Sphere fit is a least-squares algebraic fit in chip axes.  Centred moments
 * keep every normal-equation term inside int64; the symmetric positive
 * definite 3x3 system is solved by fixed-point Gauss-Seidel in Q16.16, so the
 * centre keeps sub-LSB resolution without 128-bit arithmetic.  Soft-iron
 * correction is the diagonal scale estimated from the per-axis extents when
 * the sphere residual exceeds the 10% threshold.  Mounting is a permutation
 * plus per-axis sign bits read from C1.
 */
#include "mag_cal.h"

#include <limits.h>
#include <stddef.h>

#include "config/param.h"

#define MAG_CAL_AXES         3
#define MAG_CAL_PERM_COUNT   6u
#define MAG_CAL_SPREAD_LIMIT 3277 /* 10% of Q15 */

static const uint8_t k_permutations[MAG_CAL_PERM_COUNT][MAG_CAL_AXES] = {
    { 0u, 1u, 2u },
    { 0u, 2u, 1u },
    { 1u, 0u, 2u },
    { 1u, 2u, 0u },
    { 2u, 0u, 1u },
    { 2u, 1u, 0u },
};

static const char *const k_offsetNames[MAG_CAL_AXES] = {
    "mag_ofs_x", "mag_ofs_y", "mag_ofs_z",
};

static const char *const k_scaleNames[MAG_CAL_AXES] = {
    "mag_scale_x", "mag_scale_y", "mag_scale_z",
};

static q15_t  s_samples[MAG_CAL_SAMPLES][MAG_CAL_AXES];
static uint16_t s_count;
static bool   s_active;

static int64_t abs64(int64_t v)
{
    return v < 0 ? -v : v;
}

static q15_t clampQ15(int64_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)v;
}

static int64_t q16ToInt(int64_t v)
{
    if (v >= 0) {
        return (v + 0x8000) >> 16;
    }
    return -(((-v) + 0x8000) >> 16);
}

static int32_t sampleRadius(int32_t x, int32_t y, int32_t z, const int64_t c[3])
{
    int64_t dx = (int64_t)x - c[0];
    int64_t dy = (int64_t)y - c[1];
    int64_t dz = (int64_t)z - c[2];

    return sqrtI64(dx * dx + dy * dy + dz * dz);
}

static int32_t correctedRadius(int32_t x, int32_t y, int32_t z,
                               const int64_t c[3], const q15_t scale[3])
{
    int64_t dx = (int64_t)x - c[0];
    int64_t dy = (int64_t)y - c[1];
    int64_t dz = (int64_t)z - c[2];
    int64_t qx = (dx * scale[0] + 0x4000) >> 15;
    int64_t qy = (dy * scale[1] + 0x4000) >> 15;
    int64_t qz = (dz * scale[2] + 0x4000) >> 15;

    return sqrtI64(qx * qx + qy * qy + qz * qz);
}

static void radiusStats(const int64_t c[3], int64_t *mean, int64_t *spread)
{
    int64_t sum = 0;
    int64_t lo = INT64_MAX;
    int64_t hi = 0;

    for (uint16_t i = 0; i < s_count; ++i) {
        int32_t r = sampleRadius(s_samples[i][0], s_samples[i][1],
                                 s_samples[i][2], c);
        sum += r;
        if (r < lo) {
            lo = r;
        }
        if (r > hi) {
            hi = r;
        }
    }

    *mean = (s_count != 0) ? (sum / (int64_t)s_count) : 0;
    *spread = hi - lo;
}

static void correctedRadiusStats(const int64_t c[3], const q15_t scale[3],
                                 int64_t *mean, int64_t *spread)
{
    int64_t sum = 0;
    int64_t lo = INT64_MAX;
    int64_t hi = 0;

    for (uint16_t i = 0; i < s_count; ++i) {
        int32_t r = correctedRadius(s_samples[i][0], s_samples[i][1],
                                    s_samples[i][2], c, scale);
        sum += r;
        if (r < lo) {
            lo = r;
        }
        if (r > hi) {
            hi = r;
        }
    }

    *mean = (s_count != 0) ? (sum / (int64_t)s_count) : 0;
    *spread = hi - lo;
}

static bool coverageComplete(void)
{
    uint8_t octants = 0;

    for (uint16_t i = 0; i < s_count; ++i) {
        uint8_t index = 0;

        if (s_samples[i][0] < 0) {
            index |= 0x04u;
        }
        if (s_samples[i][1] < 0) {
            index |= 0x02u;
        }
        if (s_samples[i][2] < 0) {
            index |= 0x01u;
        }
        octants |= (uint8_t)(1u << index);
    }

    return octants == 0xFFu;
}

static bool fitCentre(int64_t centre[3])
{
    int64_t sx = 0;
    int64_t sy = 0;
    int64_t sz = 0;
    int64_t sxx = 0;
    int64_t syy = 0;
    int64_t szz = 0;
    int64_t sxy = 0;
    int64_t sxz = 0;
    int64_t syz = 0;
    int64_t sqSum = 0;
    int64_t bx = 0;
    int64_t by = 0;
    int64_t bz = 0;

    for (uint16_t i = 0; i < s_count; ++i) {
        int64_t x = s_samples[i][0];
        int64_t y = s_samples[i][1];
        int64_t z = s_samples[i][2];

        sx += x;
        sy += y;
        sz += z;
        sxx += x * x;
        syy += y * y;
        szz += z * z;
        sxy += x * y;
        sxz += x * z;
        syz += y * z;
        sqSum += x * x + y * y + z * z;
    }

    int64_t meanSq = sqSum / (int64_t)s_count;

    for (uint16_t i = 0; i < s_count; ++i) {
        int64_t x = s_samples[i][0];
        int64_t y = s_samples[i][1];
        int64_t z = s_samples[i][2];
        int64_t d = (x * x + y * y + z * z) - meanSq;

        bx += x * d;
        by += y * d;
        bz += z * d;
    }

    /* Centred moments: M = sum((p-u)(p-u)^T), b = sum(p (|p|^2-mean)) and
     * M*c = b/2.  M is scaled by 2^-4, so m*c = b/32.  Rows are normalised
     * by the diagonal and solved in Q16.16.  M is symmetric positive
     * definite (a covariance matrix), so Gauss-Seidel converges. */
    int64_t n = (int64_t)s_count;
    int64_t m[MAG_CAL_AXES][MAG_CAL_AXES] = {
        { sxx - (sx * sx) / n, sxy - (sx * sy) / n, sxz - (sx * sz) / n },
        { sxy - (sx * sy) / n, syy - (sy * sy) / n, syz - (sy * sz) / n },
        { sxz - (sx * sz) / n, syz - (sy * sz) / n, szz - (sz * sz) / n },
    };
    int64_t b[MAG_CAL_AXES] = { bx, by, bz };
    int64_t a[MAG_CAL_AXES][MAG_CAL_AXES] = { { 0 } };
    int64_t rhs[MAG_CAL_AXES] = { 0 };
    int64_t x[MAG_CAL_AXES] = { 0 };

    for (int row = 0; row < MAG_CAL_AXES; ++row) {
        int64_t pivot = m[row][row] >> 4;

        if (pivot == 0) {
            return false;
        }
        for (int col = 0; col < MAG_CAL_AXES; ++col) {
            if (col != row) {
                a[row][col] = ((m[row][col] >> 4) << 16) / pivot;
            }
        }
        rhs[row] = (b[row] / (32 * pivot)) << 16;
        x[row] = rhs[row];
    }

    bool converged = false;

    for (int iteration = 0; iteration < 64; ++iteration) {
        int64_t maxDelta = 0;

        for (int row = 0; row < MAG_CAL_AXES; ++row) {
            int64_t sum = 0;

            for (int col = 0; col < MAG_CAL_AXES; ++col) {
                if (col != row) {
                    sum += a[row][col] * x[col];
                }
            }

            int64_t next = rhs[row] - (sum >> 16);
            int64_t delta = abs64(next - x[row]);

            if (delta > maxDelta) {
                maxDelta = delta;
            }
            x[row] = next;
        }

        if (maxDelta <= 256) {
            converged = true;
            break;
        }
    }

    if (!converged) {
        return false;
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        centre[axis] = q16ToInt(x[axis]);
    }
    return true;
}

static void estimateDiagonalScale(const int64_t c[3], q15_t scale[3])
{
    int32_t lo[MAG_CAL_AXES] = { INT32_MAX, INT32_MAX, INT32_MAX };
    int32_t hi[MAG_CAL_AXES] = { INT32_MIN, INT32_MIN, INT32_MIN };
    int32_t extent[MAG_CAL_AXES];
    int32_t minExtent;

    for (uint16_t i = 0; i < s_count; ++i) {
        for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
            int32_t v = s_samples[i][axis];

            if (v < lo[axis]) {
                lo[axis] = v;
            }
            if (v > hi[axis]) {
                hi[axis] = v;
            }
        }
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        extent[axis] = hi[axis] - lo[axis];
    }

    minExtent = extent[0];
    if (extent[1] < minExtent) {
        minExtent = extent[1];
    }
    if (extent[2] < minExtent) {
        minExtent = extent[2];
    }

    if (minExtent <= 0) {
        scale[0] = 32767;
        scale[1] = 32767;
        scale[2] = 32767;
        return;
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        if (extent[axis] <= 0) {
            scale[axis] = 32767;
        } else {
            scale[axis] = q15FromRat(minExtent, extent[axis]);
        }
    }

    (void)c;
}

bool magCalibInit(void)
{
    s_count = 0;
    s_active = false;

    for (uint16_t i = 0; i < MAG_CAL_SAMPLES; ++i) {
        for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
            s_samples[i][axis] = 0;
        }
    }

    return true;
}

void magCalibStart(void)
{
    s_count = 0;
    s_active = true;
}

void magCalibSample(const magSample_t *s)
{
    if (s == NULL || !s_active || s_count >= MAG_CAL_SAMPLES) {
        return;
    }

    s_samples[s_count][0] = s->mx;
    s_samples[s_count][1] = s->my;
    s_samples[s_count][2] = s->mz;
    ++s_count;
}

void magCalibAbort(void)
{
    s_count = 0;
    s_active = false;
}

bool magCalibFinish(magCalib_t *out)
{
    int64_t centre[3];
    int64_t mean = 0;
    int64_t spread = 0;
    q15_t scale[MAG_CAL_AXES] = { 32767, 32767, 32767 };
    bool valid;

    if (out == NULL || !s_active || s_count < MAG_CAL_SAMPLES) {
        return false;
    }
    if (!coverageComplete() || !fitCentre(centre)) {
        return false;
    }

    radiusStats(centre, &mean, &spread);
    if (mean <= 0) {
        return false;
    }

    valid = q15FromRat((int32_t)spread, (int32_t)mean) <= MAG_CAL_SPREAD_LIMIT;
    if (!valid) {
        estimateDiagonalScale(centre, scale);

        int64_t corrMean = 0;
        int64_t corrSpread = 0;
        correctedRadiusStats(centre, scale, &corrMean, &corrSpread);

        if (corrMean > 0) {
            valid = q15FromRat((int32_t)corrSpread, (int32_t)corrMean) <=
                    MAG_CAL_SPREAD_LIMIT;
            mean = corrMean;
        }
    }

    out->offset[0] = clampQ15(centre[0]);
    out->offset[1] = clampQ15(centre[1]);
    out->offset[2] = clampQ15(centre[2]);
    for (int row = 0; row < MAG_CAL_AXES; ++row) {
        for (int col = 0; col < MAG_CAL_AXES; ++col) {
            out->matrix[row * MAG_CAL_AXES + col] =
                (row == col) ? scale[row] : 0;
        }
    }
    out->fieldMagnitude = clampQ15(mean);
    out->valid = valid;
    s_active = false;
    return true;
}

void magCalibApply(const magCalib_t *c, magSample_t *inout)
{
    int32_t raw[MAG_CAL_AXES];

    if (c == NULL || inout == NULL) {
        return;
    }

    raw[0] = inout->mx;
    raw[1] = inout->my;
    raw[2] = inout->mz;

    int16_t corrected[MAG_CAL_AXES];

    for (int row = 0; row < MAG_CAL_AXES; ++row) {
        int64_t acc = 0;

        for (int col = 0; col < MAG_CAL_AXES; ++col) {
            acc += (int64_t)c->matrix[row * MAG_CAL_AXES + col] *
                   ((int64_t)raw[col] - c->offset[col]);
        }
        corrected[row] = clampQ15((acc + 0x4000) >> 15);
    }

    inout->mx = corrected[0];
    inout->my = corrected[1];
    inout->mz = corrected[2];
}

void magMountDefault(magMount_t *m)
{
    if (m == NULL) {
        return;
    }

    m->perm[0] = 0u;
    m->perm[1] = 1u;
    m->perm[2] = 2u;
    m->sign = MAG_AXIS_SIGN_Z;
}

void magMountApply(const magMount_t *m, const magSample_t *in, magSample_t *out)
{
    int16_t src[MAG_CAL_AXES];
    int16_t mapped[MAG_CAL_AXES];

    if (m == NULL || in == NULL || out == NULL) {
        return;
    }

    src[0] = in->mx;
    src[1] = in->my;
    src[2] = in->mz;

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        uint8_t source = m->perm[axis];
        int32_t v;

        if (source >= MAG_CAL_AXES) {
            mapped[axis] = src[axis];
            continue;
        }

        v = src[source];
        if ((m->sign & (uint8_t)(1u << axis)) != 0u) {
            v = (v == INT16_MIN) ? INT16_MAX : -v;
        }
        mapped[axis] = (int16_t)v;
    }

    out->mx = mapped[0];
    out->my = mapped[1];
    out->mz = mapped[2];
    out->timestampMs = in->timestampMs;
}

void magCalibApplyMounted(const magCalib_t *c, const magMount_t *m,
                          magSample_t *inout)
{
    magCalibApply(c, inout);
    magMountApply(m, inout, inout);
}

bool magMountFromParams(magMount_t *m)
{
    int32_t perm = 0;
    int32_t sign = 0;

    if (m == NULL) {
        return false;
    }
    if (!paramGet("mag_axis_perm", &perm) || !paramGet("mag_axis_sign", &sign)) {
        return false;
    }
    if (perm < 0 || perm >= (int32_t)MAG_CAL_PERM_COUNT || sign < 0 || sign > 7) {
        return false;
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        m->perm[axis] = k_permutations[perm][axis];
    }
    m->sign = (uint8_t)sign;
    return true;
}

bool magMountToParams(const magMount_t *m)
{
    int32_t code = -1;

    if (m == NULL || m->sign > 7u) {
        return false;
    }

    for (uint32_t candidate = 0; candidate < MAG_CAL_PERM_COUNT; ++candidate) {
        bool match = true;

        for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
            if (m->perm[axis] != k_permutations[candidate][axis]) {
                match = false;
                break;
            }
        }
        if (match) {
            code = (int32_t)candidate;
            break;
        }
    }

    if (code < 0) {
        return false;
    }

    return paramSet("mag_axis_perm", code, NULL) &&
           paramSet("mag_axis_sign", (int32_t)m->sign, NULL);
}

bool magCalibLoadParams(magCalib_t *c)
{
    magCalib_t tmp = { { 0 }, { 0 }, 0, true };
    int32_t v = 0;

    if (c == NULL) {
        return false;
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        if (!paramGet(k_offsetNames[axis], &v)) {
            return false;
        }
        tmp.offset[axis] = (q15_t)v;
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        if (!paramGet(k_scaleNames[axis], &v)) {
            return false;
        }
        tmp.matrix[axis * MAG_CAL_AXES + axis] = (q15_t)v;
    }

    *c = tmp;
    return true;
}

bool magCalibStoreParams(const magCalib_t *c)
{
    bool ok = true;

    if (c == NULL) {
        return false;
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        ok = paramSet(k_offsetNames[axis], c->offset[axis], NULL) && ok;
        ok = paramSet(k_scaleNames[axis],
                      c->matrix[axis * MAG_CAL_AXES + axis], NULL) && ok;
    }

    return ok;
}
