/*
 * RC stick commands.
 *
 * iNav evaluates the stick combination every 20 ms and fires it once when the
 * same position has been held for 20 evaluations (rc_controls.c:192-345).
 * The save-config combination is THR_LO + YAW_LO + PIT_LO + ROL_HI, i.e. the
 * outer-eight gesture: left stick bottom-left, right stick bottom-right.
 */
#include "rc/stick_commands.h"

#include "cli/console.h"
#include "config/param_defaults.h"
#include "config/storage.h"
#include "rc/rc_output.h"

/* iNav fc/rc_controls.c:173-183 compares every stick against
 * rxConfig()->mincheck/maxcheck (settings.yaml:675-687).  The receiver owns
 * the resolved values; the parameter defaults keep reduced host targets
 * working without rx.c. */
#define STICK_MINCHECK_US PARAM_MIN_CHECK_DEFAULT_US
#define STICK_MAXCHECK_US PARAM_MAX_CHECK_DEFAULT_US

extern uint16_t rxConfigMincheck(void) __attribute__((weak));
extern uint16_t rxConfigMaxcheck(void) __attribute__((weak));

#define STICK_TICK_MS     20u
#define STICK_HOLD_TICKS  20u

/* Canonical iNav AERT order used by rcChannels_t. */
#define RC_INDEX_ROLL     RC_CHANNEL_ROLL
#define RC_INDEX_PITCH    RC_CHANNEL_PITCH
#define RC_INDEX_THROTTLE RC_CHANNEL_THROTTLE
#define RC_INDEX_YAW      RC_CHANNEL_YAW

/* Same bit layout as iNav stickPositions_e: two bits per channel. */
#define STICK_BIT(channel) (1u << (2u * (channel)))
#define STICK_LO(channel)  STICK_BIT(channel)
#define STICK_HI(channel)  (2u << (2u * (channel)))

#define STICK_SAVE_CONFIG                                            \
    (STICK_LO(RC_INDEX_THROTTLE) | STICK_LO(RC_INDEX_YAW) |          \
     STICK_LO(RC_INDEX_PITCH) | STICK_HI(RC_INDEX_ROLL))

/* Reduced host binaries link this module without the owners. */
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern bool consoleIsActive(void) __attribute__((weak));
extern bool storageSaveForce(void) __attribute__((weak));
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

static uint32_t s_lastPositions;
static uint32_t s_lastTickMs;
static uint8_t s_delay;

static uint32_t channelBits(uint16_t us, uint8_t channel)
{
    uint32_t bits = 0;
    uint16_t mincheck = rxConfigMincheck != NULL ? rxConfigMincheck()
                                                 : STICK_MINCHECK_US;
    uint16_t maxcheck = rxConfigMaxcheck != NULL ? rxConfigMaxcheck()
                                                 : STICK_MAXCHECK_US;

    if (us > mincheck) {
        bits |= STICK_HI(channel);
    }
    if (us < maxcheck) {
        bits |= STICK_LO(channel);
    }
    return bits;
}

static uint32_t stickPositions(const rcChannels_t *rc)
{
    return channelBits(rc->channel[RC_INDEX_ROLL].data, RC_INDEX_ROLL) |
           channelBits(rc->channel[RC_INDEX_PITCH].data, RC_INDEX_PITCH) |
           channelBits(rc->channel[RC_INDEX_THROTTLE].data, RC_INDEX_THROTTLE) |
           channelBits(rc->channel[RC_INDEX_YAW].data, RC_INDEX_YAW);
}

void stickCommandsReset(void)
{
    s_lastPositions = 0;
    s_lastTickMs = 0;
    s_delay = 0;
}

void stickCommandsProcess(const rcChannels_t *rc, uint32_t nowMs)
{
    uint32_t positions;

    if (rc == NULL || !rc->valid || rc->count < 4U) {
        s_lastPositions = 0;
        s_delay = 0;
        return;
    }

    positions = stickPositions(rc);

    if (positions == s_lastPositions) {
        if (s_delay < 250U && (uint32_t)(nowMs - s_lastTickMs) >= STICK_TICK_MS) {
            s_lastTickMs = nowMs;
            ++s_delay;
        }
    } else {
        s_delay = 0;
        s_lastPositions = positions;
    }

    if (s_delay != STICK_HOLD_TICKS) {
        return;
    }
    if (rcOutputIsArmed != NULL && rcOutputIsArmed()) {
        return;
    }
    if (consoleIsActive != NULL && consoleIsActive()) {
        return;
    }
    if (positions == STICK_SAVE_CONFIG && storageSaveForce != NULL) {
        const bool saved = storageSaveForce();

        if (fcLogPrintf != NULL) {
            fcLogPrintf("stick: save config %s\n", saved ? "ok" : "failed");
        }
    }
}
