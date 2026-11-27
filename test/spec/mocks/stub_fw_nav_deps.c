/* P8 test_nav doubles: the nav controller reads the fixed-wing PID bank and
 * the nav parameters; the N5 tests do not link the PG/param services. */
#include "config/param.h"
#include "config/pg.h"
#include "control/pid.h"

#include <string.h>

pidProfile_t pidProfiles[MAX_PID_PROFILE_COUNT] = {
    { .bank_fw = { .pid = { [PID_POS_XY] = { 4915, 327, 524, 0 } } } },
};
systemConfig_t systemConfig;

#define STUB_PARAM_MAX 16

typedef struct {
    const char *name;
    int32_t value;
} stubParam_t;

static stubParam_t s_params[STUB_PARAM_MAX];
static int s_paramCount;
static uint32_t s_paramChangeCount;
static uint32_t s_paramGetCalls;

uint32_t stubParamGetCount(void)
{
    return s_paramGetCalls;
}

void stubParamGetReset(void)
{
    s_paramGetCalls = 0;
}

void stubParamReset(void)
{
    s_paramCount = 0;
    ++s_paramChangeCount;
    paramBindStubReset();
}

extern void paramBindStubSet(const char *name, int32_t value);
extern void paramBindStubReset(void);

void stubParamSet(const char *name, int32_t value)
{
    int index;

    ++s_paramChangeCount;
    for (index = 0; index < s_paramCount; index++) {
        if (strcmp(s_params[index].name, name) == 0) {
            s_params[index].value = value;
            paramBindStubSet(name, value);
            return;
        }
    }
    if (s_paramCount < STUB_PARAM_MAX) {
        s_params[s_paramCount].name = name;
        s_params[s_paramCount].value = value;
        s_paramCount++;
    }
    paramBindStubSet(name, value);
}

uint32_t paramChangeCount(void)
{
    return s_paramChangeCount;
}

bool paramGet(const char *name, int32_t *out)
{
    int index;

    ++s_paramGetCalls;
    if (name == NULL || out == NULL) {
        return false;
    }
    for (index = 0; index < s_paramCount; index++) {
        if (strcmp(s_params[index].name, name) == 0) {
            *out = s_params[index].value;
            return true;
        }
    }
    return false;
}
