/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#include "blackbox/blackbox.h"
#include "blackbox/blackbox_fielddefs.h"

#include "build/build_config.h"

#include "common/axis.h"
#include "common/maths.h"
#include "common/utils.h"

#include "config/feature.h"
#include "config/config.h"

#include "fc/rc_controls.h"
#include "fc/rc_rates.h"
#include "fc/rc.h"

#include "flight/pid.h"
#include "flight/tv_hold.h"
#include "flight/tv_pid.h"
#include "flight/mixer.h"
#include "flight/trainer.h"
#include "flight/leveling.h"
#include "flight/atthold.h"
#include "flight/damped_lock.h"
#include "flight/tune_advisor.h"

#include "io/beeper.h"
#include "io/ledstrip.h"

#include "drivers/time.h"

#include "pg/rx.h"
#include "pg/adjustments.h"

#include "rx/rx.h"

#include "sensors/acceleration.h"
#include "sensors/battery.h"

#include "rc_adjustments.h"


//// Config

// Stepped adjustment must remain active this long before executed
#define TRIGGER_DELAY    100

// No consegutive changes closer than this milliseconds
#define REPEAT_DELAY     200

// Continuous ("Absolute") adjustments map the channel straight to a value, so a pot
// that isn't perfectly still (ADC/RX noise, or resting right on a value boundary)
// flips the result by +-1 every tick, and every flip is a config write plus a
// blackbox event. The channel has to move more than this many us away from the last
// position that was acted on before the mapping is re-evaluated; slower drift still
// gets through because the reference only moves when it is exceeded. On a wide
// range (e.g. 975 values over 1250us) this costs about two counts of resolution.
#define CONTINUOUS_CHANNEL_DEADBAND 3

// How far (us) outside its range a continuous adjustment still follows the
// channel, clamped to the range's end. Radios send about 988-2012 us at full
// travel, so a range drawn at 1000-2000 would otherwise ignore the last few
// microseconds of a pot and leave the value wherever it was last in range.
#define CONTINUOUS_RANGE_MARGIN     25

// Timeout for the last changed adjustment (report for telemetry)
#define ADJUSTMENT_LATENCY_MS 3000


//// Internal Types

typedef int     (*getVal_f)(void);
typedef void    (*setVal_f)(int value);

typedef struct {
    char *      cfgName;
    getVal_f    cfgGet;
    setVal_f    cfgSet;
    int         cfgMin;
    int         cfgMax;
} adjustmentConfig_t;

typedef struct {
    timeMs_t deadTime;
    timeMs_t trigTime;
    int      adjValue;
    int      chValue;
} adjustmentState_t;


//// Internal Data

static adjustmentState_t adjustmentState[MAX_ADJUSTMENT_RANGE_COUNT];

static timeMs_t       adjustmentTime   = 0;
static const char *   adjustmentName   = NULL;
static int            adjustmentFunc   = 0;
static int            adjustmentValue  = 0;



//// Get/Set Functions

static int get_ADJUSTMENT_NONE(void)
{
    return 0;
}

static void set_ADJUSTMENT_NONE(__unused int value)
{
    // Nothing
}



//// Internal functions

#define ADJ_ENTRY(id, min, max)  [ADJUSTMENT_##id] = \
    {                                                       \
        .cfgName  = #id,                                    \
        .cfgMin   = (min),                                  \
        .cfgMax   = (max),                                  \
        .cfgGet   = get_ADJUSTMENT_##id,                    \
        .cfgSet   = set_ADJUSTMENT_##id,                    \
    }

static const adjustmentConfig_t adjustmentConfigs[ADJUSTMENT_FUNCTION_COUNT] =
{
    ADJ_ENTRY(NONE,                         0, 0),

    ADJ_ENTRY(RATE_PROFILE,                 1, 6),
    ADJ_ENTRY(PID_PROFILE,                  1, 6),
    ADJ_ENTRY(LED_PROFILE,                  1, 4),
    // ADJUSTMENT_OSD_PROFILE (4) intentionally has no entry here -- reserved,
    // see rc_adjustments.h. adjConfig->cfgName == NULL is already checked in
    // processRcAdjustments() below, so this hole is handled safely.

    // ADJUSTMENT_*_SRATE (5-7) intentionally have no entries -- reserved, see rc_adjustments.h.
    ADJ_ENTRY(PITCH_RC_RATE,                1, CONTROL_RATE_CONFIG_RC_RATES_MAX),
    ADJ_ENTRY(ROLL_RC_RATE,                 1, CONTROL_RATE_CONFIG_RC_RATES_MAX),
    ADJ_ENTRY(YAW_RC_RATE,                  1, CONTROL_RATE_CONFIG_RC_RATES_MAX),
    ADJ_ENTRY(PITCH_RC_EXPO,                0, CONTROL_RATE_CONFIG_RC_EXPO_MAX),
    ADJ_ENTRY(ROLL_RC_EXPO,                 0, CONTROL_RATE_CONFIG_RC_EXPO_MAX),
    ADJ_ENTRY(YAW_RC_EXPO,                  0, CONTROL_RATE_CONFIG_RC_EXPO_MAX),

    ADJ_ENTRY(PITCH_SP_BOOST_GAIN,          0, 255),
    ADJ_ENTRY(ROLL_SP_BOOST_GAIN,           0, 255),
    ADJ_ENTRY(YAW_SP_BOOST_GAIN,            0, 255),

    ADJ_ENTRY(YAW_DYN_CEILING_GAIN,         0, 250),
    ADJ_ENTRY(YAW_DYN_DEADBAND_GAIN,        0, 250),
    ADJ_ENTRY(YAW_DYN_DEADBAND_FILTER,      0, 250),

    ADJ_ENTRY(PITCH_P_GAIN,                 0, PID_GAIN_MAX),
    ADJ_ENTRY(PITCH_I_GAIN,                 0, PID_GAIN_MAX),
    ADJ_ENTRY(PITCH_D_GAIN,                 0, PID_GAIN_MAX),
    ADJ_ENTRY(PITCH_F_GAIN,                 PID_F_GAIN_MIN, PID_F_GAIN_MAX),
    ADJ_ENTRY(ROLL_P_GAIN,                  0, PID_GAIN_MAX),
    ADJ_ENTRY(ROLL_I_GAIN,                  0, PID_GAIN_MAX),
    ADJ_ENTRY(ROLL_D_GAIN,                  0, PID_GAIN_MAX),
    ADJ_ENTRY(ROLL_F_GAIN,                  PID_F_GAIN_MIN, PID_F_GAIN_MAX),
    ADJ_ENTRY(YAW_P_GAIN,                   0, PID_GAIN_MAX),
    ADJ_ENTRY(YAW_I_GAIN,                   0, PID_GAIN_MAX),
    ADJ_ENTRY(YAW_D_GAIN,                   0, PID_GAIN_MAX),
    ADJ_ENTRY(YAW_F_GAIN,                   PID_F_GAIN_MIN, PID_F_GAIN_MAX),

    ADJ_ENTRY(PITCH_B_GAIN,                 0, PID_GAIN_MAX),
    ADJ_ENTRY(ROLL_B_GAIN,                  0, PID_GAIN_MAX),
    ADJ_ENTRY(YAW_B_GAIN,                   0, PID_GAIN_MAX),

    ADJ_ENTRY(PITCH_GYRO_CUTOFF,            0, 250),
    ADJ_ENTRY(ROLL_GYRO_CUTOFF,             0, 250),
    ADJ_ENTRY(YAW_GYRO_CUTOFF,              0, 250),

    ADJ_ENTRY(PITCH_DTERM_CUTOFF,           0, 250),
    ADJ_ENTRY(ROLL_DTERM_CUTOFF,            0, 250),
    ADJ_ENTRY(YAW_DTERM_CUTOFF,             0, 250),

    ADJ_ENTRY(ANGLE_LEVEL_GAIN,             0, 200),
    // ADJUSTMENT_HORIZON_LEVEL_GAIN (46) intentionally has no entry -- reserved.
#ifdef USE_ACRO_TRAINER
    ADJ_ENTRY(ACRO_TRAINER_GAIN,            25, 255),
#endif

    ADJ_ENTRY(ACC_TRIM_PITCH,               -300, 300),
    ADJ_ENTRY(ACC_TRIM_ROLL,                -300, 300),

    ADJ_ENTRY(BATTERY_PROFILE,              1, BATTERY_PROFILE_COUNT),

    ADJ_ENTRY(MASTER_GAIN_PITCH,            MASTER_GAIN_MIN, MASTER_GAIN_MAX),
    ADJ_ENTRY(MASTER_GAIN_ROLL,             MASTER_GAIN_MIN, MASTER_GAIN_MAX),
    ADJ_ENTRY(MASTER_GAIN_YAW,              MASTER_GAIN_MIN, MASTER_GAIN_MAX),

    ADJ_ENTRY(ITERM_DECAY_TIME_ROLL,        ITERM_DECAY_TIME_MIN, ITERM_DECAY_TIME_MAX),
    ADJ_ENTRY(ITERM_DECAY_TIME_PITCH,       ITERM_DECAY_TIME_MIN, ITERM_DECAY_TIME_MAX),
    ADJ_ENTRY(ITERM_DECAY_TIME_YAW,         ITERM_DECAY_TIME_MIN, ITERM_DECAY_TIME_MAX),
    ADJ_ENTRY(ITERM_RELAX_ROLL,      ITERM_RELAX_MIN, ITERM_RELAX_MAX),
    ADJ_ENTRY(ITERM_RELAX_PITCH,     ITERM_RELAX_MIN, ITERM_RELAX_MAX),
    ADJ_ENTRY(ITERM_RELAX_YAW,       ITERM_RELAX_MIN, ITERM_RELAX_MAX),

    // ADJUSTMENT_AUTOHOVER_GAIN (87) intentionally has no entry -- reserved, like
    // ADJUSTMENT_OSD_PROFILE above.

    ADJ_ENTRY(ATTHOLD_GAIN,                 0, 250),

    ADJ_ENTRY(DAMPED_LOCK,                  0, DAMPED_LOCK_MAX),

    // ADJUSTMENT_SERVO_TRIM_ROLL/PITCH/YAW (89-91) intentionally have no entry --
    // reserved (servo trim adjustments removed).

    ADJ_ENTRY(TV_MASTER_GAIN_ROLL,          MASTER_GAIN_MIN, MASTER_GAIN_MAX),
    ADJ_ENTRY(TV_MASTER_GAIN_PITCH,         MASTER_GAIN_MIN, MASTER_GAIN_MAX),
    ADJ_ENTRY(TV_MASTER_GAIN_YAW,           MASTER_GAIN_MIN, MASTER_GAIN_MAX),

    ADJ_ENTRY(TV_ITERM_DECAY_TIME_ROLL,     ITERM_DECAY_TIME_MIN, ITERM_DECAY_TIME_MAX),
    ADJ_ENTRY(TV_ITERM_DECAY_TIME_PITCH,    ITERM_DECAY_TIME_MIN, ITERM_DECAY_TIME_MAX),
    ADJ_ENTRY(TV_ITERM_DECAY_TIME_YAW,      ITERM_DECAY_TIME_MIN, ITERM_DECAY_TIME_MAX),
    ADJ_ENTRY(TV_ITERM_RELAX_ROLL,   ITERM_RELAX_MIN, ITERM_RELAX_MAX),
    ADJ_ENTRY(TV_ITERM_RELAX_PITCH,  ITERM_RELAX_MIN, ITERM_RELAX_MAX),
    ADJ_ENTRY(TV_ITERM_RELAX_YAW,    ITERM_RELAX_MIN, ITERM_RELAX_MAX),

    ADJ_ENTRY(TV_ROLL_P_GAIN,               0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_ROLL_I_GAIN,               0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_ROLL_D_GAIN,               0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_ROLL_F_GAIN,               0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_ROLL_B_GAIN,               0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_PITCH_P_GAIN,              0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_PITCH_I_GAIN,              0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_PITCH_D_GAIN,              0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_PITCH_F_GAIN,              0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_PITCH_B_GAIN,              0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_YAW_P_GAIN,                0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_YAW_I_GAIN,                0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_YAW_D_GAIN,                0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_YAW_F_GAIN,                0, PID_GAIN_MAX),
    ADJ_ENTRY(TV_YAW_B_GAIN,                0, PID_GAIN_MAX),

    ADJ_ENTRY(TV_HOLD_GAIN,                 0, 250),

    ADJ_ENTRY(TV_PROFILE,                   1, 6),

    // Flap compensation is signed, -1000..1000 -- applyRoleWeight()
    // (flight/mixer.c) applies it as a scale on top of each tagged rule's
    // configured polarity (Reverse in the mixer table, or a negative weight
    // via CLI), so negative values flip the compensation and a model can
    // need either direction depending on the flap setup.
    // 1000 is already a full 1.0x on the flap input, generous for a
    // compensation trim; MIXER_WEIGHT_MAX itself (pg/mixer.h, 10000) is
    // never a deliberate live-tuning choice, just a typo, like every other
    // gain-style adjustment here.
    ADJ_ENTRY(FLAP_COMPENSATION_GAIN,   -1000, 1000),
    // Signed too, same shared applyRoleWeight() scaling: a negative value
    // flips the whole differential (both motors' rules together, so they
    // stay opposite each other).
    ADJ_ENTRY(DIFF_THRUST_YAW_GAIN,     -1000, 1000),

};


static void blackboxAdjustmentEvent(int adjFunc, int value)
{
#ifndef USE_BLACKBOX
    UNUSED(adjFunc);
    UNUSED(value);
#else
    if (blackboxConfig()->device) {
        flightLogEvent_inflightAdjustment_t eventData;
        eventData.adjustmentFunction = adjFunc;
        eventData.newValue = value;
        eventData.floatFlag = false;
        blackboxLogEvent(FLIGHT_LOG_EVENT_INFLIGHT_ADJUSTMENT, (flightLogEventData_t*)&eventData);
    }
#endif
}

static void updateAdjustmentData(int adjFunc, int value)
{
    const timeMs_t now = millis();

    if (adjFunc != ADJUSTMENT_NONE &&
        adjFunc != ADJUSTMENT_PID_PROFILE &&
        adjFunc != ADJUSTMENT_RATE_PROFILE &&
        adjFunc != ADJUSTMENT_LED_PROFILE &&
        adjFunc != ADJUSTMENT_TV_PROFILE)
    {
        adjustmentTime   = now;
        adjustmentName   = adjustmentConfigs[adjFunc].cfgName;
        adjustmentFunc   = adjFunc;
        adjustmentValue  = value;
    }

    if (cmp32(now, adjustmentTime) > ADJUSTMENT_LATENCY_MS) {
        adjustmentName = NULL;
    }
}

// AUX indices already exclude the primary controls. A mode or profile
// switch must never double as the lock knob. Gain knobs may be shared.
bool dampedLockChannelAvailable(int index, uint8_t channel)
{
    if (!isAuxChannelValid(channel)) {
        return false;
    }
    for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        const modeActivationCondition_t *mode = modeActivationConditions(i);
        if (!mode->linkedTo && mode->auxChannelIndex == channel && isRangeUsable(&mode->range)) {
            return false;
        }
    }
    for (int i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
        const adjustmentRange_t *range = adjustmentRanges(i);
        if (i != index && range->function == ADJUSTMENT_DAMPED_LOCK && isAuxChannelValid(range->adjChannel)) {
            return false;
        }
        if (i != index && range->adjChannel == channel && (range->function == ADJUSTMENT_PID_PROFILE ||
            range->function == ADJUSTMENT_RATE_PROFILE || range->function == ADJUSTMENT_TV_PROFILE)) {
            return false;
        }
    }
    return true;
}

void processRcAdjustments(void)
{
    bool changed = false;

    if (rxIsReceivingSignal())
    {
        bool lockAssigned = false;
        for (int index = 0; index < MAX_ADJUSTMENT_RANGE_COUNT; index++)
        {
            const adjustmentRange_t * adjRange = adjustmentRanges(index);
            const uint8_t adjFunc = adjRange->function;

            // Entry is out of range
            if (adjFunc >= ADJUSTMENT_FUNCTION_COUNT)
                continue;

            const adjustmentConfig_t * adjConfig = &adjustmentConfigs[adjFunc];

            // Entry is uninitialised
            if (adjConfig->cfgName == NULL)
                continue;

            // No value channel assigned
            if (!isAuxChannelValid(adjRange->adjChannel))
                continue;

            if (adjRange->enaChannel == 0xff || isRangeActive(adjRange->enaChannel, &adjRange->enaRange))
            {
                if (adjFunc == ADJUSTMENT_DAMPED_LOCK) {
                    if (!dampedLockChannelAvailable(index, adjRange->adjChannel)) {
                        continue;
                    }
                    const uint8_t lockChannel = adjRange->adjChannel + CONTROL_CHANNEL_COUNT;
                    if (!adjRange->adjStep && !rxHasChannelBeenValid(lockChannel)) {
                        // Not received yet: rcInput is still the centre default, not a knob
                        // position. The profile strength applies in full until it is.
                        continue;
                    }
                    lockAssigned = true;
                    if (!adjRange->adjStep) {
                        // Absolute lock knobs use the full receiver span, with
                        // off to the profile strength. No dirty flag or beeps.
                        dampedLockSetKnob(rcInput[lockChannel]);
                        continue;
                    }
                }
                adjustmentState_t * adjState = &adjustmentState[index];
                const timeMs_t now = millis();

                int adjval = adjState->adjValue;

                const int chValue = rcInput[adjRange->adjChannel + CONTROL_CHANNEL_COUNT];

                if (cmp32(now, adjState->deadTime) < 0)
                    continue;

                // Stepped adjustment
                if (adjRange->adjStep) {
                    if (abs(chValue - adjState->chValue) > 2) {
                        adjState->trigTime = now + TRIGGER_DELAY;
                        adjState->chValue = chValue;
                        continue;
                    }
                    if (cmp32(now, adjState->trigTime) < 0) {
                        continue;
                    }
                    if (isRangeActive(adjRange->adjChannel, &adjRange->adjRange1)) {
                        adjval = -adjRange->adjStep;
                    }
                    else if (isRangeActive(adjRange->adjChannel, &adjRange->adjRange2)) {
                        adjval = adjRange->adjStep;
                    }
                    else {
                        continue;
                    }
                    // A step works on the value that is live now, so compare against that
                    // too. The value this slot wrote last can be out of date: a profile
                    // switch or an MSP/CLI write changes the value underneath it, and a
                    // step landing on the old value would be dropped as "no change".
                    adjState->adjValue = adjConfig->cfgGet();
                    adjval += adjState->adjValue;
                }
                // Continuous adjustment
                else {
                    // This branch has no debounce of its own: it applies whatever the channel
                    // reads on every single tick.
                    const int rangeLower = STEP_TO_CHANNEL_VALUE(adjRange->adjRange1.startStep);
                    const int rangeUpper = STEP_TO_CHANNEL_VALUE(adjRange->adjRange1.endStep);
                    const int rangeWidth = rangeUpper - rangeLower;
                    const int valueWidth = adjRange->adjMax - adjRange->adjMin;

                    // Hold the channel reading steady inside the deadband so a noisy pot
                    // doesn't make the mapped value wander. adjState->chValue is only used
                    // by stepped mode otherwise, and an adjRange is one mode or the other.
                    // (Starts at 0 after a reset, so the first reading is always taken.)
                    if (abs(chValue - adjState->chValue) > CONTINUOUS_CHANNEL_DEADBAND) {
                        adjState->chValue = chValue;
                    }
                    const int heldValue = adjState->chValue;

                    if (rangeWidth > 0 && valueWidth > 0) {
                        const int rangeMargin = MAX(CONTINUOUS_RANGE_MARGIN, rangeWidth / (valueWidth * 2));
                        if (heldValue > rangeLower - rangeMargin && heldValue < rangeUpper + rangeMargin) {
                            const int offset = rangeWidth / 2;
                            adjval = adjRange->adjMin + ((heldValue - rangeLower) * valueWidth + offset) / rangeWidth;
                        }
                    }
                }

                // Range first, config bounds last: a range saved for wider bounds (an F range
                // from before the 0-200 % ceiling) must not take a value past what is stored
                adjval = constrain(adjval, adjRange->adjMin, adjRange->adjMax);
                adjval = constrain(adjval, adjConfig->cfgMin, adjConfig->cfgMax);

                if (adjval != adjState->adjValue) {
                    adjConfig->cfgSet(adjval);
                    tuneAdvisorTuneChanged();
                    adjval = adjConfig->cfgGet();

                    if (adjval != adjState->adjValue) {
                        updateAdjustmentData(adjFunc, adjval);
                        blackboxAdjustmentEvent(adjFunc, adjval);

                        // PID profile change does it's own confirmation, no of beeps eq profile no,
                        // a single beep here will kill that.
                        if (adjFunc != ADJUSTMENT_PID_PROFILE && adjFunc != ADJUSTMENT_TV_PROFILE)
                            beeperConfirmationBeeps(1);

                        if (adjFunc != ADJUSTMENT_DAMPED_LOCK) {
                            setConfigDirty();
                        }

                        adjState->deadTime = now + REPEAT_DELAY;
                        adjState->adjValue = adjval;

                        changed = true;
                    }
                }
            }
        }
        if (!lockAssigned) {
            dampedLockReleaseKnob();
        }
    }

    if (!changed) {
        updateAdjustmentData(ADJUSTMENT_NONE, 0);
    }
}

const char * getAdjustmentsRangeName(void)
{
    return adjustmentName;
}

int getAdjustmentsRangeFunc(void)
{
    return adjustmentFunc;
}

int getAdjustmentsRangeValue(void)
{
    return adjustmentValue;
}

INIT_CODE void adjustmentRangeInit(void)
{
    for (int index = 0; index < MAX_ADJUSTMENT_RANGE_COUNT; index++) {
        adjustmentRangeReset(index);
    }
}

INIT_CODE void adjustmentRangeReset(int index)
{
    adjustmentState[index].adjValue = 0;
    adjustmentState[index].deadTime = 0;
    adjustmentState[index].trigTime = 0;
    adjustmentState[index].chValue  = 0;

    const uint8_t adjFunc = adjustmentRanges(index)->function;

    if (adjFunc < ADJUSTMENT_FUNCTION_COUNT) {
        const adjustmentConfig_t * adjConfig = &adjustmentConfigs[adjFunc];

        if (adjConfig->cfgGet)
            adjustmentState[index].adjValue = adjConfig->cfgGet();
    }
}
