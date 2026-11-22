/*
 * RC mode activation table.
 *
 * A box is enabled by any (OR) or all (AND) of its activation conditions.
 * A condition selects an auxiliary channel and a half-open step range; the
 * step width is 25 us so a range is expressed without floating point.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/fc/rc_modes.h (boxId_e, channelRange_t,
 * modeActivationCondition_t, CHANNEL_RANGE_MIN/MAX/STEP_WIDTH,
 * MODE_OPERATOR_OR/AND, IS_RC_MODE_ACTIVE) and src/main/fc/rc_modes.c
 * (isRangeActive, updateActivatedModes).  The public surface matches iNav;
 * the derived output mode and NAV priority below are project additions.
 *
 * Exactly 16 boxes are represented.  The internal boxId_e order is the
 * BOXNAMES/BOXIDS order and therefore the MSP_STATUS bit order; the permanent
 * id is the value stored in parameters and sent over MSP_MODE_RANGES.  The
 * dense index and the permanent id are independent: TURN ASSIST is the last
 * dense entry (bit 14) with permanent id 35 (iNav fc/fc_msp_box.c:79).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "control/setpoint.h"
#include "rc/rc_channels.h"

#define BOXID_NONE 255

typedef enum {
    BOXARM = 0,
    BOXANGLE,
    BOXHORIZON,
    BOXNAVALTHOLD,
    BOXNAVRTH,
    BOXNAVPOSHOLD,
    BOXMANUAL,
    BOXFAILSAFE,
    BOXNAVWP,
    BOXAIRMODE,
    BOXNAVLAUNCH,
    BOXSERVOAUTOTRIM,
    BOXAUTOTUNE,
    BOXAUTOLEVELTRIM,
    BOXTURNASSIST,
    BOXPREARM
} boxId_e;

#define RC_MODES_BOX_COUNT 16

/*
 * iNav 8.0 fc/rc_controls.h:78-82 airmodeHandlingType_e.  The stored value is
 * the enum index, shared with the airmode_type parameter projection in
 * rcControlsConfig.airmodeHandlingType.
 */
typedef enum {
    AIRMODE_STICK_CENTER = 0,
    AIRMODE_THROTTLE_THRESHOLD,
    AIRMODE_STICK_CENTER_ONCE
} airmodeHandlingType_e;

#define CHANNEL_RANGE_MIN        900
#define CHANNEL_RANGE_MAX        2100
#define CHANNEL_RANGE_STEP_WIDTH 25

#define MIN_MODE_RANGE_STEP 0
#define MAX_MODE_RANGE_STEP 48

#define MODE_STEP_TO_CHANNEL_VALUE(step) \
    (CHANNEL_RANGE_MIN + CHANNEL_RANGE_STEP_WIDTH * (step))
/* iNav's constrain(): values outside the window clamp to the endpoint steps. */
#define CHANNEL_VALUE_TO_STEP(value) \
    (((value) <= CHANNEL_RANGE_MIN) ? MIN_MODE_RANGE_STEP : \
     (((value) >= CHANNEL_RANGE_MAX) ? MAX_MODE_RANGE_STEP : \
      (((value) - CHANNEL_RANGE_MIN) / CHANNEL_RANGE_STEP_WIDTH)))

#define IS_RANGE_USABLE(range) ((range)->startStep < (range)->endStep)

typedef struct {
    uint8_t startStep;
    uint8_t endStep;
} channelRange_t;

typedef struct {
    boxId_e         modeId;
    uint8_t         auxChannelIndex;
    channelRange_t  range;
} modeActivationCondition_t;

_Static_assert(sizeof(modeActivationCondition_t) == 8,
               "modeActivationCondition_t must match iNav's 8-byte layout");

/*
 * iNav stores 40 activation conditions (iNav rc_modes.h:91) and the PG block
 * keeps all forty, so the layout is iNav's 320-byte block.  This is the count
 * of PG slots and MSP wire entries.
 */
#define MAX_MODE_ACTIVATION_CONDITION_COUNT 40

/*
 * The append-only parameter table still owns only twelve conditions
 * (mode_activation_1..12, four fields each).  They are the v16 migration
 * source; slots 12..39 start empty and may only be written through the PG
 * array.  This count must never grow.
 */
#define RC_MODES_PARAM_CONDITION_COUNT 12

extern modeActivationCondition_t
    modeActivationConditions[MAX_MODE_ACTIVATION_CONDITION_COUNT];

/*
 * Zero all 40 slots, then install the compiled defaults into slots 0..11.
 * The neighbouring slots stay zeroed, i.e. {BOXID_NONE, 0, {0, 0}}.
 */
void rcModesResetConditions(void);

typedef enum {
    MODE_OPERATOR_OR = 0,
    MODE_OPERATOR_AND = 1
} modeOperator_e;

/* Reset to the compiled defaults, then load the parameter table. */
bool rcModesInit(void);

/* Reload operator and conditions from the parameter table. */
void rcModesLoadConfig(void);

/*
 * True when the auxiliary channel value lies inside
 * [900 + startStep * 25, 900 + endStep * 25).  A range with
 * startStep >= endStep is unusable, and an auxiliary channel beyond the
 * published channel count is inactive.
 */
bool isRangeActive(uint8_t auxChannelIndex, const channelRange_t *range);

/* Evaluate the table against the receiver snapshot and store the box mask. */
void updateActivatedModes(void);

/* Same evaluation against a frame supplied by the caller (O3 path). */
void rcModesUpdateActivated(const rcChannels_t *rc);

bool IS_RC_MODE_ACTIVE(boxId_e boxId);

/*
 * iNav fc/rc_controls.c:111-133 throttleStickIsLow().  Shared by the
 * anti-windup machine and the failsafe JustDisarm timer.
 */
bool rcModesThrottleStickIsLow(void);

/*
 * iNav navigation.c:4944-4947 isNavLaunchEnabled(): the box OR the
 * FEATURE_FW_LAUNCH bit, and only on the airplane platform.  The box is
 * registered only while the feature is off (fc/fc_msp_box.c:271-274), so the
 * two entry paths never overlap in MSP_MODE_RANGES.
 */
bool isNavLaunchEnabled(void);

/*
 * Derive STATE(AIRMODE_ACTIVE) from the platform and the AIRMODE box/feature.
 * Ported branch for branch from iNav fc/rc_modes.c:62-118.  It reads the box
 * mask from the previous evaluation, matching iNav fc_core.c:660-662 where
 * processAirmode() runs immediately before updateActivatedModes().
 */
void processAirmode(void);

/*
 * iNav fc_core.c:755-812 anti-windup state machine.  Derives STATE(ANTI_WINDUP)
 * from the handling type, throttle, roll/pitch centre status and
 * STATE(AIRMODE_ACTIVE), latches STATE(ANTI_WINDUP_DEACTIVATED) for
 * STICK_CENTER_ONCE, and resets the PID integrators on the same paths iNav
 * does.  Reads the current control mode through a weak controlGetMode().
 */
void processAntiWindup(void);

/*
 * Fixed-wing auto-mode priority (iNav fc/rc_modes.c:122-134):
 * AUTOTUNE > SERVO AUTOTRIM > AUTO LEVEL TRIM.  Returns the box state that
 * wins the priority; any other box, or an inactive chain, returns false.
 */
bool isFwAutoModeActive(boxId_e mode);

const char *rcModesBoxName(boxId_e boxId);
uint8_t rcModesBoxPermanentId(boxId_e boxId);

/*
 * iNav fc/fc_msp_box.c:118-127,185-290 builds a runtime activeBoxIds[] from the
 * enabled features and the platform, and every MSP box surface walks that list
 * while MSP_MODE_RANGES keeps permanent ids.  This project mirrors it: the
 * dense boxId_e table above stays the permanent-id lookup, and the functions
 * below expose the current active list in table order.
 *
 * Rebuild with rcModesRebuildActiveBoxes().  iNav runs initActiveBoxIds() from
 * mspFcInit() after config/sensor load (fc/fc_msp.c:4253-4255,
 * fc/fc_init.c:582-584); this firmware also rebuilds after storageLoad(), after
 * every feature-mask write and after every mixer-platform write.
 */
void rcModesRebuildActiveBoxes(void);
uint8_t rcModesActiveBoxCount(void);
bool rcModesActiveBoxAt(uint8_t activeIndex, boxId_e *out);
bool rcModesBoxIsActive(boxId_e boxId);

/* Bit i is set when the box at active index i is active (iNav
 * packBoxModeFlags(), fc/fc_msp_box.c:467-476). */
uint32_t rcModesGetActiveBoxMask(void);

/*
 * MSP_STATUS/STATUS_EX/ACTIVEBOXES box mask (iNav fc/fc_msp_box.c:386-409).
 * Every bit is the pilot box mask at the runtime active-list position; the
 * BOXFAILSAFE bit is owned by FLIGHT_MODE(FAILSAFE_MODE) instead, exactly as
 * iNav overrides it.  The active-list order is preserved.
 */
uint32_t rcModesPackBoxModeFlags(void);

/* Map a wire/parameter permanent id to an internal box. 255 maps to false. */
bool rcModesBoxFromPermanentId(uint8_t permanentId, boxId_e *out);

bool rcModesGetCondition(uint8_t index, modeActivationCondition_t *out);
bool rcModesSetCondition(uint8_t index,
                         const modeActivationCondition_t *condition);
bool rcModesClearCondition(uint8_t index);

/* Mirror one `mode_activation_<n>_<field>` parameter write into the PG table. */
bool rcModesApplyParam(const char *name);

/*
 * True when the slot still holds the table installed by rcModesResetConditions():
 * the compiled defaults for slots 0..11 and an empty slot for 12..39.  The CLI
 * uses it to leave default conditions out of `diff`.
 */
bool rcModesConditionIsDefault(uint8_t index);

uint8_t rcModesUsedConditionCount(void);
bool rcModesIsConditionPresent(boxId_e box);

modeOperator_e rcModesGetOperator(void);
bool rcModesSetOperator(modeOperator_e op);

/* 32-bit mask indexed by boxId_e (15 bits used). */
uint32_t rcModesGetBoxMask(void);

/*
 * Selected NAV box by project priority: RTH, WP, POSHOLD, ALTHOLD.  Returns
 * BOXID_NONE when no NAV box is active.
 */
boxId_e rcModesSelectedNavBox(void);

/*
 * Project mode derivation (not an iNav symbol):
 * NAV > ANGLE/HORIZON > MANUAL.  A NAV box only reaches
 * OUTPUT_MODE_NAV while a navigation solution is valid; otherwise ANGLE or
 * HORIZON yields STAB and everything else falls back to MANUAL.
 */
outputMode_t rcModesDeriveOutputMode(bool navValid);
