/*
 * T3 - scenario runner. Runs exactly one scenario per process because the
 * production modules keep static state.
 */
#include "sil.h"
#include "sil_scenarios.h"

#include <stdio.h>
#include <string.h>

static void printReport(const silScenarioEntry_t *entry,
                        const silResult_t *result)
{
    const silScenario_t *scenario = &entry->scenario;

    printf("SCENARIO %s %s\n", scenario->name,
           result->passed ? "PASS" : "FAIL");
    printf("  duration_ms=%u samples=%u steps=%u csv_rows=%u\n",
           scenario->durationMs, result->samples, result->steps,
           result->csvRows);
    printf("  peak_attitude_cdeg=%d rms_attitude_cdeg=%d\n",
           result->peakAttitudeErrorCdeg, result->rmsAttitudeErrorCdeg);
    printf("  cross_track_max_cm=%d rth_distance_cm=%d altitude_error_mm=%d\n",
           result->crossTrackMaxCm, result->rthDistanceCm,
           result->altitudeErrorMm);
    printf("  gnss_loss_transition_ms=%u missing_imu=%u missing_rc=%u "
           "missing_gnss=%u\n",
           result->gnssLossTransitionMs, result->missingImu,
           result->missingRc, result->missingGnss);
    printf("  final_mode=%d final_nav_state=%d final_failsafe_state=%d "
           "final_throttle_us=%d\n",
           result->finalMode, result->finalNavState,
           result->finalFailsafeState, result->finalThrottleUs);
    printf("  waypoints_reached=%u/%u\n", result->waypointsReached,
           scenario->waypointCount);
    printf("  axis_steps roll=%u pitch=%u yaw=%u\n", result->stepCount[0],
           result->stepCount[1], result->stepCount[2]);
    printf("  step_overshoot_us=%d,%d,%d step_settle_ms=%d,%d,%d\n",
           result->stepOvershootUs[0], result->stepOvershootUs[1],
           result->stepOvershootUs[2], result->stepSettleMs[0],
           result->stepSettleMs[1], result->stepSettleMs[2]);
    printf("  step_peak_us=%d,%d,%d step_steady_us=%d,%d,%d\n",
           result->stepPeakUs[0], result->stepPeakUs[1], result->stepPeakUs[2],
           result->stepSteadyUs[0], result->stepSteadyUs[1],
           result->stepSteadyUs[2]);
    printf("  angle_track_error_cdeg=%d\n", result->angleTrackErrorCdeg);
    if (scenario->requireSendToPhase) {
        printf("  send_to_phase_mask=%u send_to_active_seen=%d "
               "public_mode_violations=%d\n",
               result->sendToPhaseMask, result->sendToActiveSeen ? 1 : 0,
               result->sendToPublicModeViolations);
    }
    if (result->touchdownSeen) {
        printf("  touchdown distance_cm=%d lateral_cm=%d along_cm=%d\n",
               result->touchdownDistanceCm, result->touchdownLateralCm,
               result->touchdownAlongCm);
    }
    printf("  windup_drift_us=%d windup_residual_us=%d\n",
           result->windupDriftUs, result->windupResidualUs);
    if (scenario->requireManualNoImu) {
        printf("  manual_no_imu att_valid_samples=%u "
               "disarmed_throttle_max_dev_us=%d "
               "armed_throttle_max_dev_us=%d\n",
               result->attValidSamples, result->disarmedThrottleMaxDevUs,
               result->armedThrottleMaxDevUs);
        printf("  aux_mode_manual=%d aux_mode_stab=%d aux_mode_nav=%d "
               "loop_mode_manual=%d loop_mode_stab=%d loop_mode_nav_band=%d\n",
               result->auxModeManual, result->auxModeStab,
               result->auxModeNav, result->loopModeManual,
               result->loopModeStab, result->loopModeNavBand);
    }
    if (result->failure != SIL_FAIL_NONE) {
        printf("  failure=%d reason=%s", (int)result->failure,
               result->failureReason != NULL ? result->failureReason : "");
        if (result->failureFile != NULL) {
            printf(" file=%s", result->failureFile);
        }
        printf("\n");
    }
}

int main(int argc, char **argv)
{
    const silScenarioEntry_t *entry;
    silResult_t result;
    bool matched;

    if (argc >= 2 && strcmp(argv[1], "--list") == 0) {
        size_t count = 0U;
        const silScenarioEntry_t *table = silScenarioTable(&count);

        for (size_t i = 0; i < count; i++) {
            printf("%s\n", table[i].scenario.name);
        }
        return 0;
    }
    if (argc != 2) {
        fprintf(stderr, "usage: %s <scenario>|--list\n", argv[0]);
        return 2;
    }

    entry = silScenarioFind(argv[1]);
    if (entry == NULL) {
        fprintf(stderr, "unknown scenario: %s\n", argv[1]);
        return 2;
    }

    memset(&result, 0, sizeof(result));
    (void)silRun(&entry->scenario, &result);
    printReport(entry, &result);

    matched = result.passed == entry->expectPass &&
              result.failure == entry->expectedFailure;
    if (!matched) {
        printf("RESULT %s UNEXPECTED\n", entry->scenario.name);
        return 1;
    }
    printf("RESULT %s EXPECTED\n", entry->scenario.name);
    return 0;
}
