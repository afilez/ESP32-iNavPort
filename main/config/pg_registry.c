/*
 * Parameter-group registry, data and prefix matching.
 *
 * Group ids follow iNav where a counterpart exists; see pg_registry.h for the
 * citation and the INVENTED local range.
 *
 * Index space: every index reported or accepted here is an absolute setting
 * index, i.e. a position in the single ordered table exposed by paramAt() and
 * paramCount().  That is the same space iNav uses for MSP2_COMMON_PG_LIST,
 * MSP2_COMMON_SETTING_INFO and the index form of MSP2_COMMON_SETTING; see the
 * citations on pgRegistryParamRange() in pg_registry.h.
 *
 * Invariant (the assertion the MSP suite should pin; test/spec/test_msp_fc.c
 * is owned elsewhere):
 *   - every parameter resolves through pgRegistryFindByParam();
 *   - every advertised (start, end) range is contiguous and every index in it
 *     belongs to the advertising group;
 *   - pgRegistryParamRange() refuses a group whose parameters are split.
 * The range builder below enforces the second and third points, so a table
 * reorder can drop a group from PG_LIST but can never relabel a foreign
 * setting.
 */
#include "pg_registry.h"

#include "param.h"

#include <string.h>

#define PG_REGISTRY_VERSION_LAYOUT 1

/*
 * Ordered by id so PG_LIST output is stable and pgRegistryFind() can scan the
 * same array without a second index. Prefixes are disjoint on purpose: the
 * first match wins, so two groups must never claim the same parameter.
 *
 *    1 failsafe        PG_FAILSAFE_CONFIG                   parameter_group_ids.h:20
 *    2 board_alignment PG_BOARD_ALIGNMENT                   parameter_group_ids.h:21
 *   10 gyro            PG_GYRO_CONFIG                      parameter_group_ids.h:29
 *   13 serial          PG_SERIAL_CONFIG                     parameter_group_ids.h:32
 *   14 pid             PG_PID_PROFILE                      parameter_group_ids.h:33
 *   19 features        PG_FEATURE_CONFIG                   parameter_group_ids.h:38 (no C1 params)
 *   20 mixer           PG_MIXER_PROFILE                    parameter_group_ids.h:39
 *   22 imu             PG_IMU_CONFIG                       parameter_group_ids.h:41
 *   24 rx              PG_RX_CONFIG                        parameter_group_ids.h:43
 *   27 led             PG_LED_STRIP_CONFIG                 parameter_group_ids.h:46
 *   35 accelerometer   PG_ACCELEROMETER_CONFIG             parameter_group_ids.h:54
 *   40 compass         PG_COMPASS_CONFIG                   parameter_group_ids.h:60
 *   41 modes           PG_MODE_ACTIVATION_PROFILE          parameter_group_ids.h:61
 *   42 servo           PG_SERVO_PARAMS                     parameter_group_ids.h:63 (no C1 params)
 * 1003 mode_operator   PG_MODE_ACTIVATION_OPERATOR_CONFIG  parameter_group_ids.h:93
 * 2001 attitude        INVENTED: attitude gains have no iNav PG
 * 2002 pwm             INVENTED: pulse range has no iNav PG
 *
 * Prefix ownership follows iNav's setting -> PG mapping where a counterpart
 * exists: serialrx_* is PG_RX_CONFIG (settings.yaml:608,673-687), mode_operator
 * is PG_MODE_ACTIVATION_OPERATOR_CONFIG (settings.yaml:3736), and imu_axis_*
 * is the local board mounting map, i.e. PG_BOARD_ALIGNMENT
 * (settings.yaml:871-890).
 */
static const pgRegistryEntry_t s_groups[] = {
    {1,    PG_REGISTRY_VERSION_LAYOUT, "failsafe",        "failsafe_"},
    {2,    PG_REGISTRY_VERSION_LAYOUT, "board_alignment", "imu_axis_"},
    {10,   PG_REGISTRY_VERSION_LAYOUT, "gyro",            "gyro_"},
    {13,   PG_REGISTRY_VERSION_LAYOUT, "serial",          "serial_port_"},
    {14,   PG_REGISTRY_VERSION_LAYOUT, "pid",             "pid_"},
    {19,   PG_REGISTRY_VERSION_LAYOUT, "features",        NULL},
    {20,   PG_REGISTRY_VERSION_LAYOUT, "mixer",           "mix_"},
    {22,   PG_REGISTRY_VERSION_LAYOUT, "imu",             "imu_type"},
    {24,   PG_REGISTRY_VERSION_LAYOUT, "rx",              "serialrx_"},
    {27,   PG_REGISTRY_VERSION_LAYOUT, "led",             "led_"},
    {35,   PG_REGISTRY_VERSION_LAYOUT, "accelerometer",   "accel_"},
    {40,   PG_REGISTRY_VERSION_LAYOUT, "compass",         "mag_"},
    {41,   PG_REGISTRY_VERSION_LAYOUT, "modes",           "mode_activation_"},
    {42,   PG_REGISTRY_VERSION_LAYOUT, "servo",           NULL},
    {1003, PG_REGISTRY_VERSION_LAYOUT, "mode_operator",   "mode_operator"},
    {2001, PG_REGISTRY_VERSION_LAYOUT, "attitude",        "att_"},
    {2002, PG_REGISTRY_VERSION_LAYOUT, "pwm",             "pwm_"},
};

static int groupCount(void)
{
    return (int)(sizeof(s_groups) / sizeof(s_groups[0]));
}

static bool nameHasPrefix(const char *name, const char *prefix)
{
    size_t length;

    if (name == NULL || prefix == NULL) {
        return false;
    }
    length = strlen(prefix);
    return strncmp(name, prefix, length) == 0;
}

static uint16_t paramStorageSize(paramType_t type)
{
    switch (type) {
    case PARAM_U8:
    case PARAM_BOOL:
        return 1;
    case PARAM_U16:
        return 2;
    case PARAM_U32:
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    default:
        return 4;
    }
}

int pgRegistryCount(void)
{
    return groupCount();
}

const pgRegistryEntry_t *pgRegistryAt(int index)
{
    if (index < 0 || index >= groupCount()) {
        return NULL;
    }
    return &s_groups[index];
}

const pgRegistryEntry_t *pgRegistryFind(uint16_t id)
{
    for (int i = 0; i < groupCount(); i++) {
        if (s_groups[i].id == id) {
            return &s_groups[i];
        }
    }
    return NULL;
}

const pgRegistryEntry_t *pgRegistryFindByParam(const char *paramName)
{
    for (int i = 0; i < groupCount(); i++) {
        if (nameHasPrefix(paramName, s_groups[i].paramPrefix)) {
            return &s_groups[i];
        }
    }
    return NULL;
}

uint16_t pgRegistrySize(const pgRegistryEntry_t *entry)
{
    uint16_t size = 0;

    if (entry == NULL || entry->paramPrefix == NULL) {
        return 0;
    }
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        if (def != NULL && nameHasPrefix(def->name, entry->paramPrefix)) {
            size = (uint16_t)(size + paramStorageSize(def->type));
        }
    }
    return size;
}

bool pgRegistryDescribe(int index, uint16_t *id, const char **name,
                        uint16_t *size, uint16_t *version)
{
    const pgRegistryEntry_t *entry = pgRegistryAt(index);

    if (entry == NULL) {
        return false;
    }
    if (id != NULL) {
        *id = entry->id;
    }
    if (name != NULL) {
        *name = entry->name;
    }
    if (size != NULL) {
        *size = pgRegistrySize(entry);
    }
    if (version != NULL) {
        *version = entry->version;
    }
    return true;
}

bool pgRegistryParamRange(const pgRegistryEntry_t *entry, uint16_t *start,
                          uint16_t *end)
{
    int first = -1;
    int last = -1;

    if (entry == NULL || entry->paramPrefix == NULL) {
        return false;
    }
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        if (def == NULL || !nameHasPrefix(def->name, entry->paramPrefix)) {
            continue;
        }
        if (first < 0) {
            first = i;
        } else if (i != last + 1) {
            /*
             * PG_LIST can carry one (start, end) span per pgId
             * (iNav/6.0/src/main/fc/fc_msp.c:3502-3524) and the Configurator
             * labels every index inside that span with this pgId, so a group
             * whose parameters are split must not be advertised at all. The
             * alternative, emitting the enclosing min..max range, is the
             * silent mislabel/mis-write this check exists to prevent.
             */
            return false;
        }
        last = i;
    }
    if (first < 0) {
        return false;
    }
    if (start != NULL) {
        *start = (uint16_t)first;
    }
    if (end != NULL) {
        *end = (uint16_t)last;
    }
    return true;
}
