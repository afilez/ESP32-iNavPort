/*
 * iNav programming-framework logic-condition evaluation engine.
 *
 * The opcode numbering, operand numbering and stateful semantics are copied
 * from iNav 6.0 src/main/programming/logic_condition.c (STICKY :163-176,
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

#include "fc/legacy_config.h"
#include "fc/logic_conditions_internal.h"
#include "fc/rc_modes.h"
#include "math/fixed.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "platform.h"
#include "rc/rc_channels.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "target_config.h"

#include <math.h>

/* iNav logic_condition.h operand type and flight-operand numbering. */
#define OPERAND_VALUE       0
#define OPERAND_RC_CHANNEL  1
#define OPERAND_FLIGHT      2
#define OPERAND_FLIGHT_MODE 3
#define OPERAND_LC          4
#define OPERAND_GVAR        5

#define FLIGHT_HOME_DISTANCE 1
#define FLIGHT_THROTTLE_POS  14
#define FLIGHT_IS_ARMED      17
#define FLIGHT_IS_FAILSAFE   24
#define FLIGHT_GPS_SATS      8

/* Navigation sources are referenced weakly on purpose (see msp_fc.c). */
__attribute__((weak)) bool gnssGetFix(gnssFix_t *out);
__attribute__((weak)) uint8_t gnssSolutionHwStatus(void);
__attribute__((weak)) const position_t *positionGet(void);

#define GVAR_LIMIT 1000
#define LOGIC_DEGREES_TO_RADIANS 0.017453292519943295

/* iNav logicConditionFlags_e (logic_condition.h:196-199). */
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
        switch (operand->value) {
        case FLIGHT_IS_ARMED:
            *out = rcOutputIsArmed() ? 1 : 0;
            return true;
        case FLIGHT_IS_FAILSAFE:
            *out = IS_RC_MODE_ACTIVE(BOXFAILSAFE) ? 1 : 0;
            return true;
        case FLIGHT_THROTTLE_POS:
#ifdef TARGET_THROTTLE_CHANNEL
            *out = (int32_t)rxGetChannelValue(
                (uint8_t)(TARGET_THROTTLE_CHANNEL - 1));
            return true;
#else
            /* This target has no RC throttle channel; the condition is never true. */
            return false;
#endif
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
        case FLIGHT_HOME_DISTANCE: {
            /* iNav logic_condition.c:658: whole metres from the home origin. */
            const position_t *pos =
                positionGet != NULL ? positionGet() : NULL;
            int64_t sq;

            if (pos == NULL || !pos->originSet) {
                *out = 0;
                return true;
            }
            sq = (int64_t)pos->northCm * pos->northCm +
                 (int64_t)pos->eastCm * pos->eastCm;
            *out = (int32_t)(sqrtI64(sq) / 100);
            return true;
        }
        default:
            return false;
        }
    case OPERAND_FLIGHT_MODE: {
        boxId_e box;

        if (operand->value < 0 || operand->value > 255 ||
            !rcModesBoxFromPermanentId((uint8_t)operand->value, &box)) {
            return false;
        }
        *out = IS_RC_MODE_ACTIVE(box) ? 1 : 0;
        return true;
    }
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

static int32_t conditionValue(uint8_t index, uint32_t nowMs)
{
    logicCondition_t condition;
    logicConditionState_t *state = logicConditionStateAt(index);
    int32_t a;
    int32_t b;
    int32_t amplitude;
    int32_t current;

    if (state == NULL) {
        return 0;
    }
    current = state->value;

    if (!logicConditionsGet(index, &condition) || !condition.enabled) {
        return 0;
    }
    if (condition.activatorId >= 0) {
        if (condition.activatorId >= (int8_t)MAX_LOGIC_CONDITIONS ||
            logicConditionGetValue((uint8_t)condition.activatorId) == 0) {
            return 0;
        }
    }

    a = operandOrZero(&condition.operandA);
    b = operandOrZero(&condition.operandB);

    switch (condition.operation) {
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
    case 33:                                            /* SIN */
        amplitude = (b == 0) ? 500 : b;
        return (int32_t)(sin((double)a * LOGIC_DEGREES_TO_RADIANS) * amplitude);
    case 34:                                            /* COS */
        amplitude = (b == 0) ? 500 : b;
        return (int32_t)(cos((double)a * LOGIC_DEGREES_TO_RADIANS) * amplitude);
    case 35:                                            /* TAN */
        amplitude = (b == 0) ? 500 : b;
        return (int32_t)(tan((double)a * LOGIC_DEGREES_TO_RADIANS) * amplitude);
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

void logicConditionUpdateTask(uint32_t nowMs)
{
    for (uint8_t i = 0; i < MAX_LOGIC_CONDITIONS; i++) {
        logicConditionState_t *state = logicConditionStateAt(i);

        if (state != NULL) {
            state->value = (int)conditionValue(i, nowMs);
        }
    }
}
