/* P8 test_nav doubles: the nav controller reads the fixed-wing PID bank and
 * the nav parameters; the N5 tests do not link the PG/param services. */
#include "config/param.h"
#include "config/pg.h"
#include "control/pid.h"

pidProfile_t pidProfiles[MAX_PID_PROFILE_COUNT] = {
    { .bank_fw = { .pid = { [PID_POS_XY] = { 4915, 327, 524, 0 } } } },
};
systemConfig_t systemConfig;

bool paramGet(const char *name, int32_t *out)
{
    (void)name;
    (void)out;
    return false;
}
