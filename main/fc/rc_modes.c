/*
 * RC mode activation table.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/fc/rc_modes.c (isRangeActive,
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

#include "config/feature_map.h"
#include "config/param.h"
#include "config/param_defaults.h"
#include "config/pg.h"
#include "fc/runtime_config.h"
#include "rx/rx.h"

/* Reduced host targets link rc_modes without the receiver service. */
extern const rcChannels_t *rxGetChannels(void) __attribute__((weak));
extern uint16_t rxGetChannelValue(uint8_t channel) __attribute__((weak));
extern uint16_t rxConfigMincheck(void) __attribute__((weak));
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern uint32_t stateFlags __attribute__((weak));
extern bool feature(uint32_t mask) __attribute__((weak));
extern rcControlsConfig_t rcControlsConfig __attribute__((weak));
extern outputMode_t controlGetMode(void) __attribute__((weak));
extern void controlResetPidAccumulators(void) __attribute__((weak));
extern bool sensorBusBaroDetected(void) __attribute__((weak));

/* iNav THROTTLE channel index in the canonical AERT order and the min_check
 * fallback used only when the receiver service is not linked. */
#define AIRMODE_THROTTLE_CHANNEL RC_CHANNEL_THROTTLE
#define AIRMODE_RX_MIN_DEFAULT_US PARAM_MIN_CHECK_DEFAULT_US

/* iNav fc/rc_controls.c:69 AIRMODE_DEADBAND and PWM_RANGE_MIDDLE. */
#define AIRMODE_DEADBAND_US 25u
#define PWM_RANGE_MIDDLE_US 1500u
#define ANTI_WINDUP_ROLL_CHANNEL 0u
#define ANTI_WINDUP_PITCH_CHANNEL 1u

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
    {"TURN ASSIST", 35},
    {"PREARM", 51},
};

/*
 * iNav fc/fc_msp_box.c:118-127 activeBoxIds[] / activeBoxIdCount: the runtime
 * list every MSP box surface walks.  Entries are dense boxId_e values in table
 * order; the permanent id stays in s_boxes[].
 */
static boxId_e s_activeBoxes[RC_MODES_BOX_COUNT];
static uint8_t s_activeBoxCount;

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

    (void)paramBind("3d_deadband_low", &reversibleMotorsConfig.deadband_low);
    (void)paramBind("3d_deadband_high",
                    &reversibleMotorsConfig.deadband_high);
    (void)paramBind("3d_neutral", &reversibleMotorsConfig.neutral);

    /* Only the twelve append-only parameters are a load source.  Slots
     * 12..39 come from the PG block loaded by the caller. */
    for (uint8_t i = 0; i < RC_MODES_PARAM_CONDITION_COUNT; i++) {
        loadCondition(i);
    }
    rcModesRebuildActiveBoxes();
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

static bool featureIsSet(uint32_t mask)
{
    return feature != NULL && feature(mask);
}

/*
 * runtime_config.c is not linked by every reduced host target, where the weak
 * stateFlags symbol resolves to address 0.  Reading it through this guard keeps
 * the platform query safe in those executables.
 */
static bool stateFlagSet(uint32_t mask)
{
    return (&stateFlags != NULL) && ((stateFlags & mask) != 0);
}

/*
 * iNav fc/fc_msp_box.c:270-285: NAV LAUNCH is only registered while
 * FEATURE_FW_LAUNCH is off, SERVO AUTOTRIM only while FEATURE_FW_AUTOTRIM is
 * off (with the feature on, the continuous variant runs and the box must
 * disappear), and AUTO LEVEL TRIM only while a barometer is present.
 *
 * Deliberately not here yet, owned by other tasks:
 *   - the sensor, STATE and platform gates for the remaining boxes
 *     (fc_msp_box.c:190-267), owned by the platform rules.
 * Add them to this single predicate when those tasks land.
 */
static bool baroDetected(void)
{
    /* Reduced host targets do not link the sensor bus and cannot model
     * presence; they keep the historical box list. */
    if (sensorBusBaroDetected == NULL) {
        return true;
    }
    return sensorBusBaroDetected();
}

static bool boxIsInActiveList(boxId_e box)
{
    if (box == BOXNAVLAUNCH) {
        /* fc/fc_msp_box.c:271-274: airplane block, and the box is hidden
         * while the feature bit owns the launch entry. */
        return stateFlagSet(AIRPLANE) &&
               !featureIsSet(FEATURE_FW_LAUNCH);
    }
    if (box == BOXSERVOAUTOTRIM) {
        return !featureIsSet(FEATURE_FW_AUTOTRIM);
    }
    if (box == BOXAUTOTUNE) {
#ifdef USE_AUTOTUNE_FIXED_WING
        return true;
#else
        return false;
#endif
    }
    if (box == BOXAUTOLEVELTRIM) {
        return baroDetected();
    }
    return true;
}

void rcModesRebuildActiveBoxes(void)
{
    s_activeBoxCount = 0;
    for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {
        if (!boxIsInActiveList((boxId_e)i)) {
            continue;
        }
        s_activeBoxes[s_activeBoxCount++] = (boxId_e)i;
    }
}

uint8_t rcModesActiveBoxCount(void)
{
    return s_activeBoxCount;
}

bool rcModesActiveBoxAt(uint8_t activeIndex, boxId_e *out)
{
    if (activeIndex >= s_activeBoxCount) {
        return false;
    }
    if (out != NULL) {
        *out = s_activeBoxes[activeIndex];
    }
    return true;
}

bool rcModesBoxIsActive(boxId_e boxId)
{
    for (uint8_t i = 0; i < s_activeBoxCount; i++) {
        if (s_activeBoxes[i] == boxId) {
            return true;
        }
    }
    return false;
}

uint32_t rcModesGetActiveBoxMask(void)
{
    uint32_t mask = 0;

    for (uint8_t i = 0; i < s_activeBoxCount; i++) {
        if ((s_boxMask & ((uint32_t)1u << s_activeBoxes[i])) != 0) {
            mask |= (uint32_t)1u << i;
        }
    }
    return mask;
}

uint32_t rcModesPackBoxModeFlags(void)
{
    uint32_t mask = rcModesGetActiveBoxMask();

    /* iNav fc/fc_msp_box.c:400 owns BOXFAILSAFE from FLIGHT_MODE(FAILSAFE_MODE)
     * instead of IS_RC_MODE_ACTIVE(); the bit index is the active-list slot. */
    for (uint8_t i = 0; i < s_activeBoxCount; i++) {
        if (s_activeBoxes[i] != BOXFAILSAFE) {
            continue;
        }
        if (FLIGHT_MODE(FAILSAFE_MODE)) {
            mask |= (uint32_t)1u << i;
        } else {
            mask &= ~((uint32_t)1u << i);
        }
        break;
    }
    return mask;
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
    return rc->channel[channel].data >= startUs && rc->channel[channel].data < endUs;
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

bool isNavLaunchEnabled(void)
{
    return (IS_RC_MODE_ACTIVE(BOXNAVLAUNCH) ||
            featureIsSet(FEATURE_FW_LAUNCH)) &&
           stateFlagSet(AIRPLANE);
}

static bool airmodeFeatureOn(void)
{
    return feature != NULL && feature(FEATURE_AIRMODE);
}

static bool airmodeBoxOn(void)
{
    return IS_RC_MODE_ACTIVE(BOXAIRMODE);
}

static bool airmodeFeatureOrBox(void)
{
    return airmodeFeatureOn() || airmodeBoxOn();
}

static const rcControlsConfig_t *airmodeConfig(void)
{
    return (const void *)&rcControlsConfig != NULL ? &rcControlsConfig : NULL;
}

/*
 * iNav reads rcCommand[THROTTLE] (fc_core.c:415), derived from
 * rxGetChannelValue(THROTTLE) constrained to [rxConfig.mincheck, 2000]
 * (rc_controls.c:134-140).  This firmware has no separate rcCommand store, so
 * the same clamp is applied directly to the incoming throttle channel.
 */
static uint16_t airmodeThrottleUs(void)
{
    const rcChannels_t *rc = rxGetChannels != NULL ? rxGetChannels() : NULL;
    uint16_t mincheck;
    uint16_t value;

    if (rc == NULL || AIRMODE_THROTTLE_CHANNEL >= rc->count) {
        return 0;
    }
    mincheck = rxConfigMincheck != NULL ? rxConfigMincheck()
                                        : AIRMODE_RX_MIN_DEFAULT_US;
    value = rc->channel[AIRMODE_THROTTLE_CHANNEL].data;
    if (value < mincheck) {
        value = mincheck;
    }
    if (value > RC_CHANNEL_MAX_US) {
        value = RC_CHANNEL_MAX_US;
    }
    return value;
}

static void processAirmodeAirplane(void)
{
    /* iNav fc/rc_modes.c:62-68. */
    if (airmodeFeatureOrBox()) {
        ENABLE_STATE(AIRMODE_ACTIVE);
    } else {
        DISABLE_STATE(AIRMODE_ACTIVE);
    }
}

static void processAirmodeMultirotor(void)
{
    /* iNav fc/rc_modes.c:70-108. */
    const rcControlsConfig_t *config = airmodeConfig();
    uint8_t handling = config != NULL ? config->airmodeHandlingType
                                      : (uint8_t)AIRMODE_STICK_CENTER;

    if (handling == AIRMODE_STICK_CENTER ||
        handling == AIRMODE_STICK_CENTER_ONCE) {
        if (airmodeFeatureOrBox()) {
            ENABLE_STATE(AIRMODE_ACTIVE);
        } else {
            DISABLE_STATE(AIRMODE_ACTIVE);
        }
    } else if (handling == AIRMODE_THROTTLE_THRESHOLD) {
        uint16_t threshold =
            config != NULL ? config->airmodeThrottleThreshold : 1150u;
        bool armed = rcOutputIsArmed != NULL && rcOutputIsArmed();

        if (!armed) {
            /* Disarm disables airmode immediately. */
            DISABLE_STATE(AIRMODE_ACTIVE);
        } else if (!STATE(AIRMODE_ACTIVE) &&
                   airmodeThrottleUs() > threshold && airmodeFeatureOrBox()) {
            /* Only after ARMED and the throttle rises above the threshold. */
            ENABLE_STATE(AIRMODE_ACTIVE);
        } else if (STATE(AIRMODE_ACTIVE) && !airmodeFeatureOn() &&
                   !airmodeBoxOn()) {
            /* Turning the box/feature off also turns airmode off. */
            DISABLE_STATE(AIRMODE_ACTIVE);
        }
    } else {
        DISABLE_STATE(AIRMODE_ACTIVE);
    }
}

void processAirmode(void)
{
    /* iNav fc/rc_modes.c:110-118: only these two platforms derive the bit. */
    if (STATE(AIRPLANE)) {
        processAirmodeAirplane();
    } else if (STATE(MULTIROTOR)) {
        processAirmodeMultirotor();
    }
}

/*
 * iNav fc/rc_controls.c:111-133 throttleStickIsLow(): the raw THROTTLE
 * channel below rxConfig.mincheck.  Unlike the airmode threshold read, this
 * comparison is on the unclamped value.  The failsafe service shares this
 * predicate.
 *
 * mincheck comes from the min_check setting (rx/rx.h:122-125,
 * fc/settings.yaml:675-680); rx_min_usec is the separate pulse-validity
 * window (settings.yaml:757-761).  Read the resolved receiver config exactly
 * like the airmode path; rx.c falls back to the parameter default when the
 * parameter store is unavailable.
 */
bool rcModesThrottleStickIsLow(void)
{
    uint16_t value;

    if (rxGetChannelValue == NULL) {
        return false;
    }
    value = rxGetChannelValue(AIRMODE_THROTTLE_CHANNEL);
    if (featureIsSet(FEATURE_REVERSIBLE_MOTORS)) {
        /* iNav 8.0 fc/rc_controls.c:121-131: the arm/auto-disarm throttle
         * check in 3D mode is the centre deadband, strictly inside the
         * reversible low/high endpoints. */
        return value > reversibleMotorsConfig.deadband_low &&
               value < reversibleMotorsConfig.deadband_high;
    }
    return value < (rxConfigMincheck != NULL ? rxConfigMincheck()
                                             : AIRMODE_RX_MIN_DEFAULT_US);
}

static bool antiWindupThrottleIsLow(void)
{
    return rcModesThrottleStickIsLow();
}

/*
 * iNav fc/rc_controls.c:143-150 calculateRollPitchCenterStatus(): both sticks
 * inside 1500 +- AIRMODE_DEADBAND (exclusive bounds).
 */
static bool antiWindupRollPitchCentered(void)
{
    uint16_t roll;
    uint16_t pitch;

    if (rxGetChannelValue == NULL) {
        return false;
    }
    roll = rxGetChannelValue(ANTI_WINDUP_ROLL_CHANNEL);
    pitch = rxGetChannelValue(ANTI_WINDUP_PITCH_CHANNEL);
    return roll > (PWM_RANGE_MIDDLE_US - AIRMODE_DEADBAND_US) &&
           roll < (PWM_RANGE_MIDDLE_US + AIRMODE_DEADBAND_US) &&
           pitch > (PWM_RANGE_MIDDLE_US - AIRMODE_DEADBAND_US) &&
           pitch < (PWM_RANGE_MIDDLE_US + AIRMODE_DEADBAND_US);
}

static void antiWindupResetIntegrators(void)
{
    if (controlResetPidAccumulators != NULL) {
        controlResetPidAccumulators();
    }
}

void processAntiWindup(void)
{
    const rcControlsConfig_t *config = airmodeConfig();
    const uint8_t handling =
        config != NULL ? config->airmodeHandlingType
                       : (uint8_t)AIRMODE_STICK_CENTER;
    const bool armed = rcOutputIsArmed != NULL && rcOutputIsArmed();
    const bool manual =
        controlGetMode != NULL && controlGetMode() == OUTPUT_MODE_MANUAL;
    const bool throttleIsLow = antiWindupThrottleIsLow();
    const bool rollPitchCentered = antiWindupRollPitchCentered();

    /* iNav fc_core.c:754-756. */
    if (!armed) {
        DISABLE_STATE(ANTI_WINDUP_DEACTIVATED);
    }

    /* iNav fc_core.c:761-765: MANUAL mode and disarm reset the integrators. */
    if (manual || !armed) {
        DISABLE_STATE(ANTI_WINDUP);
        antiWindupResetIntegrators();
    } else if (handling == AIRMODE_STICK_CENTER) {
        /* iNav fc_core.c:766-783. */
        if (throttleIsLow) {
            if (STATE(AIRMODE_ACTIVE)) {
                /*
                 * iNav also accepts ifMotorstopFeatureEnabled() &&
                 * !STATE(FIXED_WING_LEGACY) here (fc_core.c:768).  This
                 * firmware has no FEATURE_MOTOR_STOP bit, so that
                 * sub-condition is constant false and is not invented.
                 */
                if (rollPitchCentered) {
                    ENABLE_STATE(ANTI_WINDUP);
                } else {
                    DISABLE_STATE(ANTI_WINDUP);
                }
            } else {
                DISABLE_STATE(ANTI_WINDUP);
                antiWindupResetIntegrators();
            }
        } else {
            DISABLE_STATE(ANTI_WINDUP);
        }
    } else if (handling == AIRMODE_STICK_CENTER_ONCE) {
        /* iNav fc_core.c:784-803. */
        if (throttleIsLow) {
            if (STATE(AIRMODE_ACTIVE)) {
                if (rollPitchCentered && !STATE(ANTI_WINDUP_DEACTIVATED)) {
                    ENABLE_STATE(ANTI_WINDUP);
                } else {
                    DISABLE_STATE(ANTI_WINDUP);
                }
            } else {
                DISABLE_STATE(ANTI_WINDUP);
                antiWindupResetIntegrators();
            }
        } else {
            DISABLE_STATE(ANTI_WINDUP);
            if (!rollPitchCentered) {
                ENABLE_STATE(ANTI_WINDUP_DEACTIVATED);
            }
        }
    } else if (handling == AIRMODE_THROTTLE_THRESHOLD) {
        /* iNav fc_core.c:804-812. */
        DISABLE_STATE(ANTI_WINDUP);
        if (throttleIsLow && !STATE(AIRMODE_ACTIVE)) {
            antiWindupResetIntegrators();
        }
    }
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

bool rcModesIsConditionPresent(boxId_e box)
{
    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; ++i) {
        if (modeActivationConditions[i].modeId == box) {
            return true;
        }
    }
    return false;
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
