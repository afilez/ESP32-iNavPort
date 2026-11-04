/*
 * RC mode activation table.
 *
 * Provenance: iNav 6.0 src/main/fc/rc_modes.c (isRangeActive,
 * updateActivatedModes) and src/main/fc/rc_modes.h (table representation).
 * The condition table is flat and parameter-backed; the derived output mode
 * and NAV priority are project additions documented in rc-modes.md section 4.
 *
 * Manual-first contract: the attitude loop is not validated yet, so mode
 * derivation must return OUTPUT_MODE_MANUAL unless an attitude box or a valid
 * NAV box is explicitly active.  A table that merely leaves every attitude box
 * inactive is not enough; rcModesDeriveOutputMode() only returns STAB when
 * ANGLE or HORIZON is active, so power-on with the default table can never
 * reach STAB.
 */
#include "fc/rc_modes.h"

#include <stdio.h>
#include <string.h>

#include "config/param.h"
#include "rx/rx.h"

/* Reduced host targets link rc_modes without the receiver service. */
extern const rcChannels_t *rxGetChannels(void) __attribute__((weak));
extern uint16_t rxGetChannelValue(uint8_t channel) __attribute__((weak));

#define RC_MODES_PARAM_NAME_SIZE 40

typedef struct {
    const char *name;
    uint8_t     permanentId;
} rcModesBoxDef_t;

/* BOXNAMES/BOXIDS and the MSP_STATUS bit order follow this table. */
static const rcModesBoxDef_t s_boxes[RC_MODES_BOX_COUNT] = {
    {"ARM", 0},
    {"ANGLE", 1},
    {"HORIZON", 2},
    {"NAV ALTHOLD", 3},
    {"NAV RTH", 10},
    {"NAV POSHOLD", 11},
    {"MANUAL", 12},
    {"FAILSAFE", 27},
    {"NAV WP", 28},
    {"AIR MODE", 29},
    {"NAV LAUNCH", 36},
    {"SERVO AUTOTRIM", 37},
    {"AUTO TUNE", 21},
    {"AUTO LEVEL TRIM", 54},
};

static const modeActivationCondition_t s_defaultConditions
    [RC_MODES_PARAM_CONDITION_COUNT] = {
        {BOXARM,        0, {24, 48}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
        {BOXID_NONE,    0, {0, 0}},
};

modeActivationCondition_t
    modeActivationConditions[MAX_MODE_ACTIVATION_CONDITION_COUNT];
static modeOperator_e s_operator = MODE_OPERATOR_OR;
static uint32_t s_boxMask;

void rcModesResetConditions(void)
{
    memset(modeActivationConditions, 0, sizeof(modeActivationConditions));
    /*
     * Zeroed modeId is BOXARM, not an empty slot: the permanent id of ARM is
     * 0.  Mark every slot empty first, then install the defaults, so slots
     * 12..39 read back as BOXID_NONE (the CLI prints permanent id 255) while
     * MSP still encodes them as {0, 0, 0, 0}.
     */
    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        modeActivationConditions[i].modeId = BOXID_NONE;
    }
    memcpy(modeActivationConditions, s_defaultConditions,
           sizeof(s_defaultConditions));
}

static void loadCondition(uint8_t index)
{
    char name[RC_MODES_PARAM_NAME_SIZE];
    modeActivationCondition_t condition = {BOXID_NONE, 0, {0, 0}};
    int32_t value;
    boxId_e box;

    (void)snprintf(name, sizeof(name), "mode_activation_%u_box",
                   (unsigned)(index + 1u));
    if (!paramGet(name, &value)) {
        return;
    }
    if (value == BOXID_NONE) {
        condition.modeId = BOXID_NONE;
    } else if (value >= 0 && value <= UINT8_MAX &&
               rcModesBoxFromPermanentId((uint8_t)value, &box)) {
        condition.modeId = box;
    }

    (void)snprintf(name, sizeof(name), "mode_activation_%u_aux",
                   (unsigned)(index + 1u));
    if (paramGet(name, &value)) {
        if (value >= 0 &&
            value < RC_CHANNEL_COUNT - NON_AUX_CHANNEL_COUNT) {
            condition.auxChannelIndex = (uint8_t)value;
        }
    }

    (void)snprintf(name, sizeof(name), "mode_activation_%u_start",
                   (unsigned)(index + 1u));
    if (paramGet(name, &value)) {
        if (value >= MIN_MODE_RANGE_STEP && value <= MAX_MODE_RANGE_STEP) {
            condition.range.startStep = (uint8_t)value;
        }
    }

    (void)snprintf(name, sizeof(name), "mode_activation_%u_end",
                   (unsigned)(index + 1u));
    if (paramGet(name, &value)) {
        if (value >= MIN_MODE_RANGE_STEP && value <= MAX_MODE_RANGE_STEP) {
            condition.range.endStep = (uint8_t)value;
        }
    }

    modeActivationConditions[index] = condition;
}

bool rcModesInit(void)
{
    int32_t value;

    rcModesResetConditions();
    s_operator = MODE_OPERATOR_OR;
    s_boxMask = 0;

    if (paramGet("mode_operator", &value)) {
        if (value == MODE_OPERATOR_OR || value == MODE_OPERATOR_AND) {
            s_operator = (modeOperator_e)value;
        }
    }

    /* Only the twelve append-only parameters are a load source.  Slots
     * 12..39 come from the PG block loaded by the caller. */
    for (uint8_t i = 0; i < RC_MODES_PARAM_CONDITION_COUNT; i++) {
        loadCondition(i);
    }
    return true;
}

void rcModesLoadConfig(void)
{
    (void)rcModesInit();
}

const char *rcModesBoxName(boxId_e boxId)
{
    if ((unsigned)boxId >= RC_MODES_BOX_COUNT) {
        return "";
    }
    return s_boxes[boxId].name;
}

uint8_t rcModesBoxPermanentId(boxId_e boxId)
{
    if ((unsigned)boxId >= RC_MODES_BOX_COUNT) {
        return BOXID_NONE;
    }
    return s_boxes[boxId].permanentId;
}

bool rcModesBoxFromPermanentId(uint8_t permanentId, boxId_e *out)
{
    for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {
        if (s_boxes[i].permanentId == permanentId) {
            if (out != NULL) {
                *out = (boxId_e)i;
            }
            return true;
        }
    }
    return false;
}

static bool rangeActiveInSnapshot(const rcChannels_t *rc, uint8_t auxChannelIndex,
                                  const channelRange_t *range)
{
    unsigned channel;
    uint16_t startUs;
    uint16_t endUs;

    if (rc == NULL || range == NULL || !IS_RANGE_USABLE(range)) {
        return false;
    }
    if (range->endStep > MAX_MODE_RANGE_STEP) {
        return false;
    }

    /* Unsigned: an aux index near UINT8_MAX must not wrap into a low channel. */
    channel = (unsigned)auxChannelIndex + NON_AUX_CHANNEL_COUNT;
    if (channel >= rc->count) {
        return false;
    }

    startUs = (uint16_t)MODE_STEP_TO_CHANNEL_VALUE(range->startStep);
    endUs = (uint16_t)MODE_STEP_TO_CHANNEL_VALUE(range->endStep);
    return rc->us[channel] >= startUs && rc->us[channel] < endUs;
}

bool isRangeActive(uint8_t auxChannelIndex, const channelRange_t *range)
{
    const rcChannels_t *rc;
    unsigned channel;
    uint16_t value;
    uint16_t startUs;
    uint16_t endUs;

    if (range == NULL || !IS_RANGE_USABLE(range) ||
        range->endStep > MAX_MODE_RANGE_STEP ||
        rxGetChannels == NULL || rxGetChannelValue == NULL) {
        return false;
    }

    rc = rxGetChannels();
    channel = (unsigned)auxChannelIndex + NON_AUX_CHANNEL_COUNT;
    if (rc == NULL || channel >= rc->count) {
        return false;
    }

    value = rxGetChannelValue(channel);
    startUs = (uint16_t)MODE_STEP_TO_CHANNEL_VALUE(range->startStep);
    endUs = (uint16_t)MODE_STEP_TO_CHANNEL_VALUE(range->endStep);
    return value >= startUs && value < endUs;
}

static void updateMaskFromSnapshot(const rcChannels_t *rc)
{
    uint8_t specified[RC_MODES_BOX_COUNT] = {0};
    uint8_t active[RC_MODES_BOX_COUNT] = {0};
    uint32_t mask = 0;

    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        const modeActivationCondition_t *condition = &modeActivationConditions[i];
        unsigned box = (unsigned)condition->modeId;

        if (box >= RC_MODES_BOX_COUNT) {
            continue;
        }
        if (!IS_RANGE_USABLE(&condition->range)) {
            continue;
        }
        specified[box]++;
        if (rangeActiveInSnapshot(rc, condition->auxChannelIndex,
                                  &condition->range)) {
            active[box]++;
        }
    }

    for (uint8_t box = 0; box < RC_MODES_BOX_COUNT; box++) {
        if (specified[box] == 0) {
            continue;
        }
        if (s_operator == MODE_OPERATOR_AND) {
            if (active[box] == specified[box]) {
                mask |= (uint32_t)1u << box;
            }
        } else if (active[box] > 0) {
            mask |= (uint32_t)1u << box;
        }
    }

    s_boxMask = mask;
}

void updateActivatedModes(void)
{
    updateMaskFromSnapshot(rxGetChannels != NULL ? rxGetChannels() : NULL);
}

void rcModesUpdateActivated(const rcChannels_t *rc)
{
    updateMaskFromSnapshot(rc);
}

bool IS_RC_MODE_ACTIVE(boxId_e boxId)
{
    if ((unsigned)boxId >= RC_MODES_BOX_COUNT) {
        return false;
    }
    return (s_boxMask & ((uint32_t)1u << boxId)) != 0;
}

bool isFwAutoModeActive(boxId_e mode)
{
    /* Priority: Autotune -> Autotrim -> Autolevel (iNav rc_modes.c:122-134). */

    if (mode == BOXAUTOTUNE) {
        return IS_RC_MODE_ACTIVE(BOXAUTOTUNE);
    } else if (mode == BOXSERVOAUTOTRIM) {
        return IS_RC_MODE_ACTIVE(BOXSERVOAUTOTRIM) &&
               !IS_RC_MODE_ACTIVE(BOXAUTOTUNE);
    } else if (mode == BOXAUTOLEVELTRIM) {
        return IS_RC_MODE_ACTIVE(BOXAUTOLEVELTRIM) &&
               !IS_RC_MODE_ACTIVE(BOXAUTOTUNE) &&
               !IS_RC_MODE_ACTIVE(BOXSERVOAUTOTRIM);
    }

    return false;
}

uint32_t rcModesGetBoxMask(void)
{
    return s_boxMask;
}

bool rcModesGetCondition(uint8_t index, modeActivationCondition_t *out)
{
    if (index >= MAX_MODE_ACTIVATION_CONDITION_COUNT || out == NULL) {
        return false;
    }
    *out = modeActivationConditions[index];
    return true;
}

static void storeConditionParams(uint8_t index,
                                 const modeActivationCondition_t *condition)
{
    char name[RC_MODES_PARAM_NAME_SIZE];

    (void)snprintf(name, sizeof(name), "mode_activation_%u_box",
                   (unsigned)(index + 1u));
    (void)paramSet(name,
                   condition->modeId == BOXID_NONE
                       ? (int32_t)BOXID_NONE
                       : (int32_t)rcModesBoxPermanentId(condition->modeId),
                   NULL);
    (void)snprintf(name, sizeof(name), "mode_activation_%u_aux",
                   (unsigned)(index + 1u));
    (void)paramSet(name, (int32_t)condition->auxChannelIndex, NULL);
    (void)snprintf(name, sizeof(name), "mode_activation_%u_start",
                   (unsigned)(index + 1u));
    (void)paramSet(name, (int32_t)condition->range.startStep, NULL);
    (void)snprintf(name, sizeof(name), "mode_activation_%u_end",
                   (unsigned)(index + 1u));
    (void)paramSet(name, (int32_t)condition->range.endStep, NULL);
}

bool rcModesSetCondition(uint8_t index,
                         const modeActivationCondition_t *condition)
{
    if (index >= MAX_MODE_ACTIVATION_CONDITION_COUNT || condition == NULL) {
        return false;
    }

    modeActivationConditions[index] = *condition;
    if (index < RC_MODES_PARAM_CONDITION_COUNT) {
        storeConditionParams(index, &modeActivationConditions[index]);
    }
    return true;
}

/*
 * Apply one `set mode_activation_<n>_<field>` write to the PG table.  The
 * parameter is a mirror; without this the CLI edit would only change the
 * value that a later boot would ignore.
 */
bool rcModesApplyParam(const char *name)
{
    static const char prefix[] = "mode_activation_";
    const char *cursor;
    unsigned slot = 0;
    const char *field;
    int32_t value;

    if (name == NULL || strncmp(name, prefix, sizeof(prefix) - 1) != 0) {
        return false;
    }
    cursor = name + sizeof(prefix) - 1;
    if (*cursor < '1' || *cursor > '9') {
        return false;
    }
    while (*cursor >= '0' && *cursor <= '9') {
        slot = slot * 10u + (unsigned)(*cursor - '0');
        cursor++;
    }
    if (slot == 0 || slot > RC_MODES_PARAM_CONDITION_COUNT || *cursor != '_') {
        return false;
    }
    field = cursor + 1;
    if (!paramGet(name, &value)) {
        return false;
    }

    modeActivationCondition_t *condition = &modeActivationConditions[slot - 1];
    boxId_e box;

    if (strcmp(field, "box") == 0) {
        if (value == BOXID_NONE) {
            condition->modeId = BOXID_NONE;
        } else if (value >= 0 && value <= UINT8_MAX &&
                   rcModesBoxFromPermanentId((uint8_t)value, &box)) {
            condition->modeId = box;
        } else {
            return false;
        }
    } else if (strcmp(field, "aux") == 0) {
        condition->auxChannelIndex = (uint8_t)value;
    } else if (strcmp(field, "start") == 0) {
        condition->range.startStep = (uint8_t)value;
    } else if (strcmp(field, "end") == 0) {
        condition->range.endStep = (uint8_t)value;
    } else {
        return false;
    }
    return true;
}

bool rcModesClearCondition(uint8_t index)
{
    modeActivationCondition_t condition = {BOXID_NONE, 0, {0, 0}};

    return rcModesSetCondition(index, &condition);
}

bool rcModesConditionIsDefault(uint8_t index)
{
    static const modeActivationCondition_t empty = {BOXID_NONE, 0, {0, 0}};
    const modeActivationCondition_t *def;

    if (index >= MAX_MODE_ACTIVATION_CONDITION_COUNT) {
        return false;
    }
    def = index < RC_MODES_PARAM_CONDITION_COUNT ? &s_defaultConditions[index]
                                                 : &empty;
    return memcmp(def, &modeActivationConditions[index], sizeof(*def)) == 0;
}

uint8_t rcModesUsedConditionCount(void)
{
    /* MSP_MODE_RANGES always reports the full iNav table, empty slots
     * included, so the reply length is fixed at 40 * 4 bytes. */
    return MAX_MODE_ACTIVATION_CONDITION_COUNT;
}

modeOperator_e rcModesGetOperator(void)
{
    return s_operator;
}

bool rcModesSetOperator(modeOperator_e op)
{
    if (op != MODE_OPERATOR_OR && op != MODE_OPERATOR_AND) {
        return false;
    }
    s_operator = op;
    (void)paramSet("mode_operator", (int32_t)op, NULL);
    return true;
}

boxId_e rcModesSelectedNavBox(void)
{
    if (IS_RC_MODE_ACTIVE(BOXNAVRTH)) {
        return BOXNAVRTH;
    }
    if (IS_RC_MODE_ACTIVE(BOXNAVWP)) {
        return BOXNAVWP;
    }
    if (IS_RC_MODE_ACTIVE(BOXNAVPOSHOLD)) {
        return BOXNAVPOSHOLD;
    }
    if (IS_RC_MODE_ACTIVE(BOXNAVALTHOLD)) {
        return BOXNAVALTHOLD;
    }
    return BOXID_NONE;
}

outputMode_t rcModesDeriveOutputMode(bool navValid)
{
    /*
     * iNav keeps navigation above MANUAL: fc_core.c only uses manual
     * passthrough while navigationRequiresAngleMode() is false.
     */
    if (navValid && rcModesSelectedNavBox() != BOXID_NONE) {
        return OUTPUT_MODE_NAV;
    }
    /*
     * Pilot override over the attitude modes.  Every other combination falls
     * through to MANUAL, so ARM, FAILSAFE and AIR MODE never select STAB.
     */
    if (IS_RC_MODE_ACTIVE(BOXMANUAL)) {
        return OUTPUT_MODE_MANUAL;
    }
    if (IS_RC_MODE_ACTIVE(BOXANGLE) || IS_RC_MODE_ACTIVE(BOXHORIZON)) {
        return OUTPUT_MODE_STAB;
    }
    return OUTPUT_MODE_MANUAL;
}
