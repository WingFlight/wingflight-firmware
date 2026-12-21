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
#include "flight/servos.h"
#include "flight/trainer.h"
#include "flight/leveling.h"
#include "flight/atthold.h"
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

// Stepped servo trims are nudged in flight with a momentary switch. One press gives
// exactly one step: the step lands once the switch has been in position for
// TRIM_TRIGGER_DELAY. Holding it starts repeating after TRIM_HOLD_DELAY, then steps
// every TRIM_REPEAT_DELAY. A new press is seen even while waiting out the hold delay,
// so quick taps each give their step.
#define TRIM_TRIGGER_DELAY  40
#define TRIM_HOLD_DELAY     500
#define TRIM_REPEAT_DELAY   50

// Switch positions are hundreds of us apart, so a few us of jitter on a stepped servo
// trim channel is noise, not a new press. (Other stepped adjustments use 2us.)
#define TRIM_CHANNEL_JITTER 10

// Continuous servo trims follow the pot; this is the fastest they are applied.
#define TRIM_CONTINUOUS_DELAY 20

// Continuous ("Absolute") SERVO_TRIM_* maps a channel position straight to a servo
// trim with no per-tick increment of its own, unlike stepped mode's adjStep -- so
// once the link-settle gate below trusts a reading, it would otherwise move the
// servo trim by the whole adjustment range in a single tick. Cap how far
// one applied tick may move it instead -- this is what actually prevents a snap (the
// settle gate only decides when a reading is trusted, not how fast it may move the
// output), and it's what lets continuous mode track the channel live on every tick
// with no hold-still debounce: a bad reading can only nudge the output a little
// before the next good one corrects it back. TRIM_CONTINUOUS_DELAY (20ms) is the fastest
// consecutive applies can land (see the deadTime assignment below), so this yields a
// worst-case rate of ~200us/sec -- the full +-200 range takes ~2s, matching
// AUTOTRIM_WINDOW_MS's order of magnitude. Any real tick rate slower than that only
// makes the effective rate more conservative, never faster. Stepped mode is
// unaffected: it already can't snap.
#define SERVO_TRIM_MAX_STEP_PER_TICK 4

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

// Servo trims move physical control surfaces, so their adjustment channels are
// treated as untrustworthy until the RX link has been continuously valid for this
// long. This rides out the garbage/failsafe-hold frames some receivers emit for a
// moment right at boot, or when the link is reacquired after a brief drop, before
// the pilot's actual stick/pot positions can be trusted -- mirrors the RX layer's
// own MAX_INVALID_PULSE_TIME_MS hold window for bad channel data. Some setups (e.g.
// a channel fed by a secondary receiver or a telemetry-derived source) bring the
// adjustment channel online noticeably later than the link itself, so this is kept
// generous: a trim is not worth acting on until well after everything has settled.
#define SERVO_TRIM_LINK_SETTLE_MS 1000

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
    bool     held;      // stepped servo trim: this press has already given its first step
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

    ADJ_ENTRY(PITCH_SRATE,                  0, CONTROL_RATE_CONFIG_SUPER_RATE_MAX),
    ADJ_ENTRY(ROLL_SRATE,                   0, CONTROL_RATE_CONFIG_SUPER_RATE_MAX),
    ADJ_ENTRY(YAW_SRATE,                    0, CONTROL_RATE_CONFIG_SUPER_RATE_MAX),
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

    ADJ_ENTRY(SERVO_TRIM_ROLL,             -200, 200),
    ADJ_ENTRY(SERVO_TRIM_PITCH,            -200, 200),
    ADJ_ENTRY(SERVO_TRIM_YAW,             -200, 200),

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

static bool isServoTrimAdjustment(int adjFunc)
{
    return adjFunc == ADJUSTMENT_SERVO_TRIM_ROLL ||
        adjFunc == ADJUSTMENT_SERVO_TRIM_PITCH ||
        adjFunc == ADJUSTMENT_SERVO_TRIM_YAW;
}

/*
 * Continuous ("Absolute") SERVO_TRIM_* maps a pot/channel position straight to a
 * value, so that value must not be saved: after a reboot the pot would apply itself
 * again on top of the saved result. It drives a runtime-only axis trim instead (see
 * setServoAxisRuntimeTrim()), which starts from zero and just follows the pot.
 * Switch-stepped SERVO_TRIM_* edits the saved trim. Neither changes the servo center.
 */
static bool isRuntimeServoTrim(const adjustmentRange_t *adjRange)
{
    return isServoTrimAdjustment(adjRange->function) && !adjRange->adjStep;
}

static int servoTrimAxis(int adjFunc)
{
    return adjFunc - ADJUSTMENT_SERVO_TRIM_ROLL;
}

static int getAdjustmentValue(const adjustmentRange_t *adjRange, const adjustmentConfig_t *adjConfig)
{
    if (isRuntimeServoTrim(adjRange))
        return getServoAxisRuntimeTrim(servoTrimAxis(adjRange->function));

    return adjConfig->cfgGet();
}

static void setAdjustmentValue(const adjustmentRange_t *adjRange, const adjustmentConfig_t *adjConfig, int value)
{
    if (isRuntimeServoTrim(adjRange))
        setServoAxisRuntimeTrim(servoTrimAxis(adjRange->function), value);
    else
        adjConfig->cfgSet(value);
}

/*
 * Re-read the value of every SERVO_TRIM_* adjustment range after something other
 * than the range itself has changed the saved trims (AUTO TRIM), so adjState->adjValue
 * is not left holding a stale value to compare the next step against.
 */
void resyncServoTrimAdjustments(void)
{
    for (int index = 0; index < MAX_ADJUSTMENT_RANGE_COUNT; index++) {
        if (isServoTrimAdjustment(adjustmentRanges(index)->function)) {
            adjustmentRangeReset(index);
        }
    }
}

/*
 * Tracks how long the RX link has been continuously up, used by
 * processRcAdjustments() to gate SERVO_TRIM_* adjustments. Must be called on
 * every processRcAdjustments() tick (regardless of whether the signal is
 * currently present) so the timer correctly restarts on every fresh
 * acquisition/reacquisition, not just the very first one at boot.
 */
static bool isServoTrimLinkSettled(void)
{
    static bool wasReceivingSignal = false;
    static timeMs_t signalAcquiredAt = 0;

    const bool receiving = rxIsReceivingSignal();
    const timeMs_t now = millis();

    if (receiving && !wasReceivingSignal) {
        signalAcquiredAt = now;
    }
    wasReceivingSignal = receiving;

    return receiving && cmp32(now, signalAcquiredAt + SERVO_TRIM_LINK_SETTLE_MS) >= 0;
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

void processRcAdjustments(void)
{
    bool changed = false;

    // Always evaluated, even if the signal is currently down, so the settle timer
    // below tracks every link acquisition rather than just the first one at boot.
    const bool servoTrimLinkSettled = isServoTrimLinkSettled();

    if (rxIsReceivingSignal())
    {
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

            // Refuse to touch a servo trim on a link that hasn't proven stable yet --
            // see SERVO_TRIM_LINK_SETTLE_MS.
            if (isServoTrimAdjustment(adjFunc) && !servoTrimLinkSettled)
                continue;

            if (adjRange->enaChannel == 0xff || isRangeActive(adjRange->enaChannel, &adjRange->enaRange))
            {
                adjustmentState_t * adjState = &adjustmentState[index];
                const timeMs_t now = millis();

                int adjval = adjState->adjValue;

                const int chValue = rcInput[adjRange->adjChannel + CONTROL_CHANNEL_COUNT];

                const bool steppedTrim = adjRange->adjStep && isServoTrimAdjustment(adjFunc);
                const int chJitter = steppedTrim ? TRIM_CHANNEL_JITTER : 2;

                // A new press of a stepped trim switch ends the wait for the previous one.
                if (steppedTrim && abs(chValue - adjState->chValue) > chJitter)
                    adjState->deadTime = now;

                if (cmp32(now, adjState->deadTime) < 0)
                    continue;

                // Stepped adjustment
                if (adjRange->adjStep) {
                    if (abs(chValue - adjState->chValue) > chJitter) {
                        adjState->trigTime = now + (steppedTrim ? TRIM_TRIGGER_DELAY : TRIGGER_DELAY);
                        adjState->chValue = chValue;
                        adjState->held = false;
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
                    adjState->adjValue = getAdjustmentValue(adjRange, adjConfig);
                    adjval += adjState->adjValue;
                }
                // Continuous adjustment
                else {
                    // This branch has no debounce of its own: it applies whatever the channel
                    // reads on every single tick. For SERVO_TRIM_*, that's intentional -- the
                    // whole point of this mode is to track a pot/channel live. Snap protection
                    // comes from the settle gate above (don't trust a reading until the link
                    // has proven stable) and the output-side slew limit below (can't move the
                    // servo trim faster than SERVO_TRIM_MAX_STEP_PER_TICK regardless of what
                    // the input reports), not from requiring the input to sit still first --
                    // that would defeat live tracking, which is what continuous mode is for.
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

                    // See SERVO_TRIM_MAX_STEP_PER_TICK -- slew the applied value toward the
                    // mapped target instead of jumping straight to it, so a single trusted
                    // frame can no longer snap the servo trim outright.
                    if (isServoTrimAdjustment(adjFunc)) {
                        adjval = adjState->adjValue + constrain(adjval - adjState->adjValue,
                            -SERVO_TRIM_MAX_STEP_PER_TICK, SERVO_TRIM_MAX_STEP_PER_TICK);
                    }
                }

                // Range first, config bounds last: a range saved for wider bounds (an F range
                // from before the 0-200 % ceiling) must not take a value past what is stored
                adjval = constrain(adjval, adjRange->adjMin, adjRange->adjMax);
                adjval = constrain(adjval, adjConfig->cfgMin, adjConfig->cfgMax);

                if (adjval != adjState->adjValue) {
                    setAdjustmentValue(adjRange, adjConfig, adjval);
                    tuneAdvisorTuneChanged();
                    adjval = getAdjustmentValue(adjRange, adjConfig);

                    if (adjval != adjState->adjValue) {
                        updateAdjustmentData(adjFunc, adjval);
                        blackboxAdjustmentEvent(adjFunc, adjval);

                        // PID profile change does it's own confirmation, no of beeps eq profile no,
                        // a single beep here will kill that. A held stepped trim beeps only on
                        // the first step of the press, not on every repeat.
                        if (adjFunc != ADJUSTMENT_PID_PROFILE && adjFunc != ADJUSTMENT_TV_PROFILE &&
                            !(steppedTrim && adjState->held))
                            beeperConfirmationBeeps(1);

                        // A runtime-only trim is not part of the saved config.
                        if (!isRuntimeServoTrim(adjRange))
                            setConfigDirty();

                        if (steppedTrim) {
                            adjState->deadTime = now + (adjState->held ? TRIM_REPEAT_DELAY : TRIM_HOLD_DELAY);
                            adjState->held = true;
                        }
                        else if (isServoTrimAdjustment(adjFunc)) {
                            adjState->deadTime = now + TRIM_CONTINUOUS_DELAY;
                        }
                        else {
                            adjState->deadTime = now + REPEAT_DELAY;
                        }
                        adjState->adjValue = adjval;

                        changed = true;
                    }
                }
            }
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
    adjustmentState[index].held     = false;

    const uint8_t adjFunc = adjustmentRanges(index)->function;

    if (adjFunc < ADJUSTMENT_FUNCTION_COUNT) {
        const adjustmentConfig_t * adjConfig = &adjustmentConfigs[adjFunc];

        if (adjConfig->cfgGet)
            adjustmentState[index].adjValue = getAdjustmentValue(adjustmentRanges(index), adjConfig);
    }
}
