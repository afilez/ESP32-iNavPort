/*
 * iNav programming-framework logic-condition evaluation engine.
 *
 * The opcode numbering, operand numbering and stateful semantics are copied
 * from iNav 7.1.0-RC1 src/main/programming/logic_condition.c (STICKY :163-176,
 * EDGE :177-199, DELAY :200-217, TIMER :218-228, DELTA :229-241,
 * GVAR_INC/DEC :242-253).  Unsupported (T3) opcodes evaluate 0 and are
 * reported by logicConditionOperationSupported(); they have no placeholder
 * implementation.
 *
 * The engine owns the per-frame pass: logicConditionUpdateTask() advances all
 * 64 slots once and stores the result.  logicConditionGetValue() is a pure
 * cache read, so calling it repeatedly inside one frame never advances state.
 */

#include "fc/logic_conditions.h"

#include "attitude/attitude.h"
#include "cli/console.h"
#include "fc/legacy_config.h"
#include "fc/logic_conditions_internal.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "math/div64.h"
#include "math/fixed.h"
#include "math/units.h"
#include "nav/alt_estimator.h"
#include "nav/gnss_solution.h"
#include "nav/nav.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "platform.h"
#include "rc/rc_channels.h"
#include "rc/failsafe.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "target_config.h"


/* iNav logic_condition.h:91-101 operand types. */
#define OPERAND_VALUE       0
#define OPERAND_RC_CHANNEL  1
#define OPERAND_FLIGHT      2
#define OPERAND_FLIGHT_MODE 3
#define OPERAND_LC          4
#define OPERAND_GVAR        5
#define OPERAND_WAYPOINTS   7

/*
 * iNav logic_condition.h:117-160 logicFlightOperands_e.  Only the operands
 * this firmware can source are listed here; every other number stays
 * unsupported (operandValue() returns false, i.e. value 0).
 */
#define FLIGHT_HOME_DISTANCE      1
#define FLIGHT_GPS_SATS           8
#define FLIGHT_GROUND_SPEED       9
#define FLIGHT_ALTITUDE           12
#define FLIGHT_VERTICAL_SPEED     13
#define FLIGHT_THROTTLE_POS       14
#define FLIGHT_ATTITUDE_ROLL      15
#define FLIGHT_ATTITUDE_PITCH     16
#define FLIGHT_IS_ARMED           17
#define FLIGHT_IS_AUTOLAUNCH      18
#define FLIGHT_IS_EMERGENCY_LANDING 21
#define FLIGHT_IS_RTH             22
#define FLIGHT_IS_LANDING         23
#define FLIGHT_IS_FAILSAFE        24
#define FLIGHT_GPS_VALID          31
#define FLIGHT_ATTITUDE_YAW       40

/*
 * iNav logic_condition.h:162-180 logicFlightModeOperands_e.  These are
 * operand numbers, not box permanent ids.
 */
#define FM_FAILSAFE           0
#define FM_MANUAL             1
#define FM_RTH                2
#define FM_POSHOLD            3
#define FM_CRUISE             4
#define FM_ALTHOLD            5
#define FM_ANGLE              6
#define FM_HORIZON            7
#define FM_AIR                8
#define FM_USER1              9
#define FM_USER2              10
#define FM_COURSE_HOLD        11
#define FM_USER3              12
#define FM_USER4              13
#define FM_ACRO               14
#define FM_WAYPOINT_MISSION   15
#define FM_ANGLEHOLD          16

/* iNav logic_condition.h:182-197 logicWaypointOperands_e. */
#define WP_IS_WP              0
#define WP_INDEX              1
#define WP_ACTION             2
#define WP_NEXT_ACTION        3
#define WP_DISTANCE           4
#define WP_DISTANCE_FROM      5
#define WP_USER1_ACTION       6
#define WP_USER2_ACTION       7
#define WP_USER3_ACTION       8
#define WP_USER4_ACTION       9
#define WP_USER1_ACTION_NEXT  10
#define WP_USER2_ACTION_NEXT  11
#define WP_USER3_ACTION_NEXT  12
#define WP_USER4_ACTION_NEXT  13

/*
 * Navigation, attitude, altitude, console and launch sources are referenced
 * weakly on purpose (same pattern as msp_fc.c and rc_modes.c): the reduced
 * host targets link the engine without those services and resolve the
 * reference to NULL.  The FC target links the real owners.
 */
__attribute__((weak)) bool gnssGetFix(gnssFix_t *out);
__attribute__((weak)) uint8_t gnssSolutionHwStatus(void);
__attribute__((weak)) const position_t *positionGet(void);
__attribute__((weak)) navState_t navGetMode(void);
__attribute__((weak)) bool navEmergencyLandingActive(void);
__attribute__((weak)) const altEstimate_t *altEstimatorGet(void);
__attribute__((weak)) bool attitudeGetSnapshot(attitudeSnapshot_t *out);
__attribute__((weak)) uint16_t waypointActiveIndex(void);
__attribute__((weak)) bool waypointGet(uint16_t wpNumber, waypoint_t *out);
__attribute__((weak)) int32_t waypointDistanceCm(const position_t *from,
                                                 const waypoint_t *to);
__attribute__((weak)) outputMode_t controlGetMode(void);
__attribute__((weak)) bool consoleIsActive(void);
__attribute__((weak)) bool fcLaunchIsActive(void);
__attribute__((weak)) bool failsafeIsActive(void);

#define GVAR_LIMIT 1000

/* iNav logicConditionFlags_e (logic_condition.h:203-206). */
#define LOGIC_CONDITION_FLAG_LATCH            (1u << 0)
#define LOGIC_CONDITION_FLAG_TIMEOUT_SATISFIED (1u << 1)

static int32_t clampI32(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static void gvarWrite(int32_t index, int32_t value)
{
    if (index < 0 || index >= (int32_t)MSP_LEGACY_GVAR_COUNT) {
        return;
    }
    if (value > GVAR_LIMIT) {
        value = GVAR_LIMIT;
    } else if (value < -GVAR_LIMIT) {
        value = -GVAR_LIMIT;
    }
    mspLegacyConfig()->globalVariables[index] = value;
}

static int32_t gvarRead(int32_t index)
{
    if (index < 0 || index >= (int32_t)MSP_LEGACY_GVAR_COUNT) {
        return 0;
    }
    return mspLegacyConfigConst()->globalVariables[index];
}

static int32_t scaleRange(int32_t x, int32_t inMin, int32_t inMax,
                          int32_t outMin, int32_t outMax)
{
    int32_t span = inMax - inMin;

    if (span == 0) {
        return outMin;
    }
    return (int32_t)(((int64_t)(x - inMin) * (outMax - outMin)) / span +
                     outMin);
}

static int32_t constrainInt(int32_t value, int32_t min, int32_t max)
{
    if (value < min) {
        return min;
    }
    if (value > max) {
        return max;
    }
    return value;
}

static bool navModeIs(navState_t mode)
{
    return navGetMode != NULL && navGetMode() == mode;
}

/*
 * iNav logic_condition.c:863-941 logicConditionGetFlightModeOperandValue().
 * Project bindings are noted per case; an unsupported operand returns false
 * so the caller sees the neutral 0, never a box permanent id or an alias.
 */
static bool flightModeOperandValue(int32_t operand, int32_t *out)
{
    switch (operand) {
    case FM_FAILSAFE:
        /* iNav FLIGHT_MODE(FAILSAFE_MODE); rc/failsafe.c owns the flag. */
        *out = FLIGHT_MODE(FAILSAFE_MODE) ? 1 : 0;
        return true;
    case FM_MANUAL:
        /* iNav FLIGHT_MODE(MANUAL_MODE); project: O3 control mode. */
        *out = (controlGetMode != NULL &&
                controlGetMode() == OUTPUT_MODE_MANUAL) ? 1 : 0;
        return true;
    case FM_RTH:
        /* iNav FLIGHT_MODE(NAV_RTH_MODE); project: N5 nav mode. */
        *out = navModeIs(NAV_RTH) ? 1 : 0;
        return true;
    case FM_POSHOLD:
        /* iNav FLIGHT_MODE(NAV_POSHOLD_MODE); project: BOXNAVPOSHOLD. */
        *out = IS_RC_MODE_ACTIVE(BOXNAVPOSHOLD) ? 1 : 0;
        return true;
    case FM_ALTHOLD:
        /* iNav FLIGHT_MODE(NAV_ALTHOLD_MODE); project: BOXNAVALTHOLD. */
        *out = IS_RC_MODE_ACTIVE(BOXNAVALTHOLD) ? 1 : 0;
        return true;
    case FM_ANGLE:
        /* iNav FLIGHT_MODE(ANGLE_MODE); project: BOXANGLE. */
        *out = IS_RC_MODE_ACTIVE(BOXANGLE) ? 1 : 0;
        return true;
    case FM_HORIZON:
        /* iNav FLIGHT_MODE(HORIZON_MODE); project: BOXHORIZON. */
        *out = IS_RC_MODE_ACTIVE(BOXHORIZON) ? 1 : 0;
        return true;
    case FM_AIR:
        /* iNav FLIGHT_MODE(AIRMODE_ACTIVE); rc_modes.c derives the state. */
        *out = STATE(AIRMODE_ACTIVE) ? 1 : 0;
        return true;
    case FM_WAYPOINT_MISSION:
        /* iNav FLIGHT_MODE(NAV_WP_MODE); project: N5 nav mode. */
        *out = navModeIs(NAV_WP) ? 1 : 0;
        return true;
    case FM_CRUISE:
    case FM_COURSE_HOLD:
    case FM_ACRO:
    case FM_ANGLEHOLD:
    case FM_USER1:
    case FM_USER2:
    case FM_USER3:
    case FM_USER4:
        /* No project source: course hold, cruise, acro, angle-hold and the
         * four USER boxes are not first-class modes in this tree. */
        return false;
    default:
        return false;
    }
}

/*
 * iNav logic_condition.c:650-861 logicConditionGetFlightOperandValue().
 * Units follow iNav: cm, cm/s, degrees, percent and whole metres.
 */
static bool flightOperandValue(int32_t operand, int32_t *out)
{
    const position_t *pos = positionGet != NULL ? positionGet() : NULL;

    switch (operand) {
    case FLIGHT_HOME_DISTANCE:
        /* iNav logic_condition.c:658: whole metres from the home origin. */
        if (pos == NULL || !pos->originSet) {
            *out = 0;
            return true;
        }
        {
            int64_t sq = (int64_t)pos->northCm * pos->northCm +
                         (int64_t)pos->eastCm * pos->eastCm;

            *out = (int32_t)(sqrtI64(sq) / 100);
        }
        return true;
    case FLIGHT_GPS_SATS: {
        /* iNav logic_condition.c:690: HW unavailable/unhealthy reads 0. */
        uint8_t status = gnssSolutionHwStatus != NULL
                             ? gnssSolutionHwStatus()
                             : 0U;
        gnssFix_t fix;

        if (status == 2U || status == 3U) {
            *out = 0;
            return true;
        }
        *out = (gnssGetFix != NULL && gnssGetFix(&fix))
                   ? (int32_t)fix.satellites
                   : 0;
        return true;
    }
    case FLIGHT_GROUND_SPEED:
        /* iNav gpsSol.groundSpeed (cm/s); N3 publishes the same value. */
        *out = pos != NULL ? pos->groundSpeedCms : 0;
        return true;
    case FLIGHT_ALTITUDE: {
        const altEstimate_t *estimate =
            altEstimatorGet != NULL ? altEstimatorGet() : NULL;

        /* iNav getEstimatedActualPosition(Z), cm positive up. */
        *out = estimate != NULL ? estimate->altitudeCm : 0;
        return true;
    }
    case FLIGHT_VERTICAL_SPEED: {
        const altEstimate_t *estimate =
            altEstimatorGet != NULL ? altEstimatorGet() : NULL;

        /* iNav getEstimatedActualVelocity(Z), cm/s positive up. */
        *out = estimate != NULL ? estimate->climbCms / Q16_ONE : 0;
        return true;
    }
    case FLIGHT_THROTTLE_POS:
#ifdef TARGET_THROTTLE_CHANNEL
        *out = (int32_t)rxGetChannelValue(RC_CHANNEL_THROTTLE);
        return true;
#else
        /* This target has no RC throttle channel; the condition is never true. */
        return false;
#endif
    case FLIGHT_ATTITUDE_ROLL: {
        attitudeSnapshot_t att;

        /* iNav attitude.values.roll is deci-degrees; this tree stores
         * centidegrees, so the single conversion boundary is /100. */
        *out = 0;
        if (attitudeGetSnapshot != NULL && attitudeGetSnapshot(&att)) {
            *out = constrainInt(att.rollCentideg / 100, -180, 180);
        }
        return true;
    }
    case FLIGHT_ATTITUDE_PITCH: {
        attitudeSnapshot_t att;

        *out = 0;
        if (attitudeGetSnapshot != NULL && attitudeGetSnapshot(&att)) {
            *out = constrainInt(att.pitchCentideg / 100, -180, 180);
        }
        return true;
    }
    case FLIGHT_ATTITUDE_YAW: {
        attitudeSnapshot_t att;

        *out = 0;
        if (attitudeGetSnapshot != NULL && attitudeGetSnapshot(&att)) {
            *out = constrainInt(att.yawCentideg / 100, 0, 360);
        }
        return true;
    }
    case FLIGHT_IS_ARMED:
        *out = rcOutputIsArmed() ? 1 : 0;
        return true;
    case FLIGHT_IS_AUTOLAUNCH:
        /* iNav NAV_CTL_LAUNCH; fc_main.c publishes s_launchControlling. */
        *out = (fcLaunchIsActive != NULL && fcLaunchIsActive()) ? 1 : 0;
        return true;
    case FLIGHT_IS_EMERGENCY_LANDING:
        /* iNav NAV_CTL_EMERG; P10 emergency-landing FSM. */
        *out = (navEmergencyLandingActive != NULL &&
                navEmergencyLandingActive()) ? 1 : 0;
        return true;
    case FLIGHT_IS_RTH:
        /* iNav NAV_AUTO_RTH; project: N5 nav mode. */
        *out = navModeIs(NAV_RTH) ? 1 : 0;
        return true;
    case FLIGHT_IS_LANDING:
        /* iNav NAV_CTL_LAND / FW_AUTOLAND; project publishes
         * STATE(LANDING_DETECTED) from the landing detector. */
        *out = STATE(LANDING_DETECTED) ? 1 : 0;
        return true;
    case FLIGHT_IS_FAILSAFE:
        /* iNav flight/failsafe.c phase != FAILSAFE_IDLE; project service. */
        *out = (failsafeIsActive != NULL && failsafeIsActive()) ? 1 : 0;
        return true;
    case FLIGHT_GPS_VALID:
        /* iNav STATE(GPS_FIX); gnss_solution.c sets it only for a fresh 3D
         * fix meeting gps_min_sats, never from link communication alone. */
        *out = STATE(GPS_FIX) ? 1 : 0;
        return true;
    default:
        return false;
    }
}

static int32_t waypointUserActionValue(uint16_t wpNumber, int16_t mask)
{
    waypoint_t wp;

    if (waypointGet == NULL || !waypointGet(wpNumber, &wp)) {
        return 0;
    }
    return (wp.p3 & mask) == mask ? 1 : 0;
}

/*
 * iNav logic_condition.c:551-648 logicConditionGetWaypointOperandValue().
 * The project models waypoint 0 as home and mission points 1..count, and
 * exposes the active mission number through waypointActiveIndex().
 */
static bool waypointOperandValue(int32_t operand, int32_t *out)
{
    const position_t *pos = positionGet != NULL ? positionGet() : NULL;
    uint16_t activeIndex = waypointActiveIndex != NULL
                               ? waypointActiveIndex()
                               : 0U;
    waypoint_t wp;

    switch (operand) {
    case WP_IS_WP:
        /* iNav navGetCurrentStateFlags() & NAV_AUTO_WP. */
        *out = navModeIs(NAV_WP) ? 1 : 0;
        return true;
    case WP_INDEX:
        /* iNav NAV_Status.activeWpNumber, 1-based. */
        *out = (int32_t)activeIndex;
        return true;
    case WP_ACTION:
        *out = (waypointGet != NULL && waypointGet(activeIndex, &wp))
                   ? (int32_t)wp.action
                   : 0;
        return true;
    case WP_NEXT_ACTION:
        *out = (waypointGet != NULL &&
                waypointGet((uint16_t)(activeIndex + 1U), &wp))
                   ? (int32_t)wp.action
                   : 0;
        return true;
    case WP_DISTANCE:
        /* iNav calculateDistanceToDestination(active) / 100, whole metres. */
        *out = 0;
        if (navModeIs(NAV_WP) && pos != NULL && waypointDistanceCm != NULL &&
            waypointGet != NULL && waypointGet(activeIndex, &wp)) {
            *out = waypointDistanceCm(pos, &wp) / 100;
        }
        return true;
    case WP_DISTANCE_FROM:
        /* iNav activeWpIndex - 1, i.e. the waypoint just passed. */
        *out = 0;
        if (navModeIs(NAV_WP) && activeIndex > 0U && pos != NULL &&
            waypointDistanceCm != NULL && waypointGet != NULL &&
            waypointGet((uint16_t)(activeIndex - 1U), &wp)) {
            *out = waypointDistanceCm(pos, &wp) / 100;
        }
        return true;
    case WP_USER1_ACTION:
        *out = waypointUserActionValue((uint16_t)(activeIndex - 1U),
                                       NAV_WP_USER1);
        return true;
    case WP_USER2_ACTION:
        *out = waypointUserActionValue((uint16_t)(activeIndex - 1U),
                                       NAV_WP_USER2);
        return true;
    case WP_USER3_ACTION:
        *out = waypointUserActionValue((uint16_t)(activeIndex - 1U),
                                       NAV_WP_USER3);
        return true;
    case WP_USER4_ACTION:
        *out = waypointUserActionValue((uint16_t)(activeIndex - 1U),
                                       NAV_WP_USER4);
        return true;
    case WP_USER1_ACTION_NEXT:
        *out = waypointUserActionValue(activeIndex, NAV_WP_USER1);
        return true;
    case WP_USER2_ACTION_NEXT:
        *out = waypointUserActionValue(activeIndex, NAV_WP_USER2);
        return true;
    case WP_USER3_ACTION_NEXT:
        *out = waypointUserActionValue(activeIndex, NAV_WP_USER3);
        return true;
    case WP_USER4_ACTION_NEXT:
        *out = waypointUserActionValue(activeIndex, NAV_WP_USER4);
        return true;
    default:
        return false;
    }
}

/* Returns false when the operand has no value this firmware can source. */
static bool operandValue(const logicOperand_t *operand, int32_t *out)
{
    if (operand == NULL || out == NULL) {
        return false;
    }

    switch (operand->type) {
    case OPERAND_VALUE:
        *out = operand->value;
        return true;
    case OPERAND_RC_CHANNEL:
        if (operand->value < 1 || operand->value > RC_CHANNEL_COUNT) {
            return false;
        }
        *out = (int32_t)rxGetChannelValue((uint8_t)(operand->value - 1));
        return true;
    case OPERAND_FLIGHT:
        return flightOperandValue(operand->value, out);
    case OPERAND_FLIGHT_MODE:
        return flightModeOperandValue(operand->value, out);
    case OPERAND_WAYPOINTS:
        return waypointOperandValue(operand->value, out);
    case OPERAND_LC: {
        logicConditionState_t *state;

        if (operand->value < 0) {
            return false;
        }
        state = logicConditionStateAt((uint8_t)operand->value);
        if (state == NULL) {
            return false;
        }
        *out = state->value;
        return true;
    }
    case OPERAND_GVAR:
        if (operand->value < 0 ||
            operand->value >= (int32_t)MSP_LEGACY_GVAR_COUNT) {
            return false;
        }
        *out = gvarRead(operand->value);
        return true;
    default:
        return false;
    }
}

static int32_t operandOrZero(const logicOperand_t *operand)
{
    int32_t value = 0;

    (void)operandValue(operand, &value);
    return value;
}

static int32_t logicQ30ToInt(int64_t value)
{
    if (value >= 0) {
        return (int32_t)(value >> 30);
    }
    return -(int32_t)((-value) >> 30);
}

static int32_t conditionCompute(const logicCondition_t *condition,
                                logicConditionState_t *state, uint32_t nowMs)
{
    int32_t a = operandOrZero(&condition->operandA);
    int32_t b = operandOrZero(&condition->operandB);
    int32_t amplitude;
    int32_t current = state->value;

    switch (condition->operation) {
    case 0: return 1;                                   /* TRUE */
    case 1: return a == b;                              /* EQUAL */
    case 2: return a > b;                               /* GREATER_THAN */
    case 3: return a < b;                               /* LOWER_THAN */
    case 4: return a < 1333;                            /* LOW */
    case 5: return a >= 1333 && a <= 1666;              /* MID */
    case 6: return a > 1666;                            /* HIGH */
    case 7: return a && b;                              /* AND */
    case 8: return a || b;                              /* OR */
    case 9: return a != b;                              /* XOR */
    case 10: return !(a && b);                          /* NAND */
    case 11: return !(a || b);                          /* NOR */
    case 12: return !a;                                 /* NOT */
    case 13:                                            /* STICKY */
        if (a) {
            return 1;
        }
        if (b) {
            return 0;
        }
        return current;
    case 14: return clampI32((int64_t)a + b);           /* ADD */
    case 15: return clampI32((int64_t)a - b);           /* SUB */
    case 16: return clampI32((int64_t)a * b);           /* MUL */
    case 17: return b != 0 ? a / b : a;                 /* DIV */
    case 18:                                            /* GVAR_SET */
        gvarWrite(a, b);
        return b;
    case 19:                                            /* GVAR_INC */
        gvarWrite(a, gvarRead(a) + b);
        return gvarRead(a);
    case 20:                                            /* GVAR_DEC */
        gvarWrite(a, gvarRead(a) - b);
        return gvarRead(a);
    case 33: {                                          /* SIN */
        int32_t sinQ30;
        int32_t cosQ30;

        amplitude = (b == 0) ? 500 : b;
        radSinCosQ30((rad_t)((int64_t)a * DEG_TO_RAD_Q16), &sinQ30, &cosQ30);
        return logicQ30ToInt((int64_t)sinQ30 * amplitude);
    }
    case 34: {                                          /* COS */
        int32_t sinQ30;
        int32_t cosQ30;

        amplitude = (b == 0) ? 500 : b;
        radSinCosQ30((rad_t)((int64_t)a * DEG_TO_RAD_Q16), &sinQ30, &cosQ30);
        return logicQ30ToInt((int64_t)cosQ30 * amplitude);
    }
    case 35: {                                          /* TAN */
        int32_t sinQ30;
        int32_t cosQ30;

        amplitude = (b == 0) ? 500 : b;
        radSinCosQ30((rad_t)((int64_t)a * DEG_TO_RAD_Q16), &sinQ30, &cosQ30);
        return (int32_t)fcDivS64U32((int64_t)sinQ30 * amplitude,
                                    cosQ30 < 0 ? (uint32_t)-cosQ30
                                               : (uint32_t)cosQ30);
    }
    case 36:                                            /* MAP_INPUT */
        if (b == 0) {
            return 0;
        }
        if (a < 0) {
            a = 0;
        } else if (a > b) {
            a = b;
        }
        return scaleRange(a, 0, b, 0, 1000);
    case 37:                                            /* MAP_OUTPUT */
        if (a < 0) {
            a = 0;
        } else if (a > 1000) {
            a = 1000;
        }
        return scaleRange(a, 0, 1000, 0, b);
    case 40: return b != 0 ? a % b : a;                 /* MODULUS */
    case 43: return a < b ? a : b;                      /* MIN */
    case 44: return a > b ? a : b;                      /* MAX */
    case 47:                                            /* EDGE */
        if (a && state->timeout == 0 &&
            !(state->flags & LOGIC_CONDITION_FLAG_TIMEOUT_SATISFIED)) {
            state->timeout = (b < 100) ? nowMs : nowMs + (uint32_t)b;
            state->flags |= LOGIC_CONDITION_FLAG_TIMEOUT_SATISFIED;
            return 1;
        }
        if (state->timeout > 0) {
            if (state->timeout < nowMs) {
                state->timeout = 0;
            } else {
                return 1;
            }
        }
        if (!a) {
            state->flags &= (uint8_t)~LOGIC_CONDITION_FLAG_TIMEOUT_SATISFIED;
        }
        return 0;
    case 48:                                            /* DELAY */
        if (a) {
            if (state->timeout == 0) {
                state->timeout = nowMs + (uint32_t)b;
            } else if (nowMs > state->timeout) {
                state->flags |= LOGIC_CONDITION_FLAG_TIMEOUT_SATISFIED;
                return 1;
            } else if (state->flags & LOGIC_CONDITION_FLAG_TIMEOUT_SATISFIED) {
                return 1;
            }
        } else {
            state->timeout = 0;
            state->flags &= (uint8_t)~LOGIC_CONDITION_FLAG_TIMEOUT_SATISFIED;
        }
        return 0;
    case 49:                                            /* TIMER */
        if (state->timeout == 0 || (nowMs > state->timeout && !current)) {
            state->timeout = nowMs + (uint32_t)a;
            return 1;
        }
        if (nowMs > state->timeout && current) {
            state->timeout = nowMs + (uint32_t)b;
            return 0;
        }
        return current;
    case 50:                                            /* DELTA */
    {
        int32_t difference = state->lastValue - a;

        state->lastValue = a;
        if (difference < 0) {
            difference = -difference;
        }
        return difference >= b;
    }
    case 51:                                            /* APPROX_EQUAL */
    {
        int32_t offset = a / 100;

        return b >= (a - offset) && b <= (a + offset);
    }
    default:
        return 0;
    }
}

/*
 * iNav logic_condition.c:516-548 logicConditionProcess().  The latch request
 * lives in the record flags; the latched state lives in the per-condition
 * state flags.  A latched condition is frozen at its current value and an
 * inactive activator (or a disabled record) forces the value to 0 while the
 * state latch itself is left untouched, exactly as iNav does.
 */
static int32_t conditionValue(uint8_t index, uint32_t nowMs)
{
    logicCondition_t condition;
    logicConditionState_t *state = logicConditionStateAt(index);
    int32_t newValue;

    if (state == NULL) {
        return 0;
    }
    if (!logicConditionsGet(index, &condition) || !condition.enabled) {
        return 0;
    }
    if (condition.activatorId >= 0) {
        if (condition.activatorId >= (int8_t)MAX_LOGIC_CONDITIONS ||
            logicConditionGetValue((uint8_t)condition.activatorId) == 0) {
            return 0;
        }
    }
    if ((state->flags & LOGIC_CONDITION_FLAG_LATCH) != 0U) {
        return state->value;
    }

    newValue = conditionCompute(&condition, state, nowMs);
    if (newValue != 0 &&
        (condition.flags & LOGIC_CONDITION_FLAG_LATCH) != 0U) {
        state->flags |= LOGIC_CONDITION_FLAG_LATCH;
    }
    return newValue;
}

FC_HOT_CODE void logicConditionUpdateTask(uint32_t nowMs)
{
    bool cliActive = consoleIsActive != NULL && consoleIsActive();

    for (uint8_t i = 0; i < MAX_LOGIC_CONDITIONS; i++) {
        logicConditionState_t *state = logicConditionStateAt(i);

        if (state == NULL) {
            continue;
        }
        if (cliActive) {
            /* iNav logic_condition.c:520 and :546-547: cliMode gates the
             * evaluation and the false branch zeroes the value.  The latch
             * state flag is deliberately not cleared. */
            state->value = 0;
        } else {
            state->value = (int)conditionValue(i, nowMs);
        }
    }
}
