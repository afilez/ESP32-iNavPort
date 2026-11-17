/*
 * INAV feature mask.
 *
 * INAV keeps one runtime bitfield (fc/config.h:41-68) that the CLI `feature`
 * command and MSP_FEATURE read and write.  This module owns the same bitfield
 * in the feature_mask parameter; subsystems ask feature(FEATURE_X) at run
 * time instead of treating a build switch as the answer.
 *
 * Bits whose subsystem this firmware does not implement still persist: INAV
 * stores whatever the host writes and the consumer simply never runs.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define FEATURE_RX_PPM              (1u << 0)
#define FEATURE_GEOZONE             (1u << 4)
#define FEATURE_VBAT                (1u << 6)
#define FEATURE_GPS                 (1u << 7)
#define FEATURE_TELEMETRY           (1u << 10)
#define FEATURE_CURRENT_METER       (1u << 11)
#define FEATURE_REVERSIBLE_MOTORS   (1u << 12)
#define FEATURE_RSSI_ADC            (1u << 15)
#define FEATURE_LED_STRIP           (1u << 16)
#define FEATURE_DASHBOARD           (1u << 17)
#define FEATURE_BLACKBOX            (1u << 19)
#define FEATURE_TRANSPONDER         (1u << 21)
#define FEATURE_AIRMODE             (1u << 22)
#define FEATURE_SUPEREXPO_RATES     (1u << 23)
#define FEATURE_VTX                 (1u << 24)
#define FEATURE_PWM_OUTPUT_ENABLE   (1u << 28)
#define FEATURE_OSD                 (1u << 29)
#define FEATURE_FW_LAUNCH           (1u << 30)
#define FEATURE_FW_AUTOTRIM         (1u << 31)

/*
 * Bits this firmware acts on.  The value seeds feature_mask so a fresh or
 * migrated board boots with the same capabilities the earlier build editor
 * used to bake in.
 */
#define FEATURE_LOCAL_DEFAULT                                                 \
    (FEATURE_OSD | FEATURE_PWM_OUTPUT_ENABLE | FEATURE_LED_STRIP |             \
     FEATURE_CURRENT_METER | FEATURE_TELEMETRY | FEATURE_VBAT)

/* Seed feature_mask; call once after paramInit(). */
bool featureInit(void);

bool feature(uint32_t mask);
void featureSet(uint32_t mask);
void featureClear(uint32_t mask);
void featureClearAll(void);
uint32_t featureMask(void);

bool featureApplyMask(uint32_t mask);
