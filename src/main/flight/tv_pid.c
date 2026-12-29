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
#include <string.h>
#include <math.h>

#include "platform.h"

#include "common/axis.h"
#include "common/filter.h"
#include "common/maths.h"

#include "pg/tv_pid.h"

#include "sensors/gyro.h"

#include "config/config.h"

#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/airborne.h"
#include "flight/pid.h"
#include "flight/mixer.h"
#include "flight/trainer.h"
#include "flight/hold_engine.h"
#include "flight/reverse_flight.h"
#include "flight/tv_hold.h"

#include "tv_pid.h"

// Deliberately not sharing state/statics with flight/pid.c: the two loops stay
// textually independent so either can be tuned, debugged, or removed without
// touching the other.

typedef struct {
    pidAxisCoef_t coef[PID_AXIS_COUNT];
    tvPidAxisData_t data[PID_AXIS_COUNT];

    float masterGain[PID_AXIS_COUNT]; // Live per-axis P/I/D/F scale (1.0 = unscaled) - see tvPidProfile_t.master_gain
    uint8_t gainCurveIndex[PID_AXIS_COUNT]; // 0=none, 1..GAIN_CURVE_COUNT - see tvPidProfile_t.gain_curve

    uint8_t itermRelaxLevel[PID_AXIS_COUNT];

    float itermDecayRate[PID_AXIS_COUNT];
    float itermDecayLimit;

    float errorLimit[PID_AXIS_COUNT];

    filter_t gyrorFilter[PID_AXIS_COUNT];
    pt1Filter_t relaxFilter[PID_AXIS_COUNT];
    difFilter_t dtermFilter[PID_AXIS_COUNT];
    difFilter_t btermFilter[PID_AXIS_COUNT];
} tvPidData_t;

static FAST_DATA_ZERO_INIT tvPidData_t tvPid;


float tvPidGetOutput(int axis)
{
    return tvPid.data[axis].pidSum;
}

// What the TV loop's feedforward would command for this rate, with no gyro correction.
// MANUAL with bidirectional (4D) throttle drives the gimbal with it (setpoint.c).
float tvPidGetFeedforward(int axis, float rate)
{
    return tvPid.coef[axis].Kf * tvPid.masterGain[axis] * rate;
}

const tvPidAxisData_t * tvPidGetAxisData(void)
{
    return tvPid.data;
}

static uint32_t tvPidScaleToCentiPercent(float scale)
{
    return lrintf(fmaxf(0.0f, scale) * 10000.0f);
}

static uint32_t tvPidGainToCenti(float gain)
{
    return lrintf(fmaxf(0.0f, gain) * 100.0f);
}

// Mirrors pidGetRuntimeGains() for this loop, following tvPidApplyAxis():
// master gain (with its curve) scales P, I, D and F, B is unscaled, and there
// is no throttle or speed attenuation.
void tvPidGetRuntimeGains(tvPidRuntimeGains_t *runtimeGains)
{
    memset(runtimeGains, 0, sizeof(*runtimeGains));

    for (int axis = 0; axis < PID_AXIS_COUNT; axis++) {
        const pidf_t *raw = &currentTvPidProfile->pid[axis];
        const float gainCurve = pidGetGainCurveScale(tvPid.gainCurveIndex[axis], axis);
        const float masterGain = tvPid.masterGain[axis] * gainCurve;

        runtimeGains->raw[axis] = *raw;
        runtimeGains->masterGain[axis] = currentTvPidProfile->master_gain[axis];
        runtimeGains->gainCurve[axis] = tvPidScaleToCentiPercent(gainCurve);
        runtimeGains->gainCurvePosition[axis] = tvPidScaleToCentiPercent(pidGetGainCurvePosition(axis));

        runtimeGains->effective[axis].P = tvPidGainToCenti(raw->P * masterGain);
        runtimeGains->effective[axis].I = tvPidGainToCenti(raw->I * masterGain);
        runtimeGains->effective[axis].D = tvPidGainToCenti(raw->D * masterGain);
        runtimeGains->effective[axis].F = tvPidGainToCenti(raw->F * masterGain);
        runtimeGains->effective[axis].B = tvPidGainToCenti(raw->B);
    }
}

void tvPidReset(void)
{
    memset(tvPid.data, 0, sizeof(tvPid.data));
}


//// Adjustment functions

int get_ADJUSTMENT_TV_PROFILE(void)
{
    return getCurrentTvProfileIndex() + 1;
}

void set_ADJUSTMENT_TV_PROFILE(int value)
{
    changeTvProfile(value - 1);
}

int get_ADJUSTMENT_TV_MASTER_GAIN_ROLL(void)
{
    return currentTvPidProfile->master_gain[PID_ROLL];
}

void set_ADJUSTMENT_TV_MASTER_GAIN_ROLL(int value)
{
    currentTvPidProfile->master_gain[PID_ROLL] = value;
    tvPid.masterGain[PID_ROLL] = value * 0.01f;
}

int get_ADJUSTMENT_TV_MASTER_GAIN_PITCH(void)
{
    return currentTvPidProfile->master_gain[PID_PITCH];
}

void set_ADJUSTMENT_TV_MASTER_GAIN_PITCH(int value)
{
    currentTvPidProfile->master_gain[PID_PITCH] = value;
    tvPid.masterGain[PID_PITCH] = value * 0.01f;
}

int get_ADJUSTMENT_TV_MASTER_GAIN_YAW(void)
{
    return currentTvPidProfile->master_gain[PID_YAW];
}

void set_ADJUSTMENT_TV_MASTER_GAIN_YAW(int value)
{
    currentTvPidProfile->master_gain[PID_YAW] = value;
    tvPid.masterGain[PID_YAW] = value * 0.01f;
}

int get_ADJUSTMENT_TV_ITERM_DECAY_TIME_ROLL(void)
{
    return currentTvPidProfile->iterm_decay_time[PID_ROLL];
}

void set_ADJUSTMENT_TV_ITERM_DECAY_TIME_ROLL(int value)
{
    currentTvPidProfile->iterm_decay_time[PID_ROLL] = value;
    tvPid.itermDecayRate[PID_ROLL] = pidItermDecayRate(value);
}

int get_ADJUSTMENT_TV_ITERM_DECAY_TIME_PITCH(void)
{
    return currentTvPidProfile->iterm_decay_time[PID_PITCH];
}

void set_ADJUSTMENT_TV_ITERM_DECAY_TIME_PITCH(int value)
{
    currentTvPidProfile->iterm_decay_time[PID_PITCH] = value;
    tvPid.itermDecayRate[PID_PITCH] = pidItermDecayRate(value);
}

int get_ADJUSTMENT_TV_ITERM_DECAY_TIME_YAW(void)
{
    return currentTvPidProfile->iterm_decay_time[PID_YAW];
}

void set_ADJUSTMENT_TV_ITERM_DECAY_TIME_YAW(int value)
{
    currentTvPidProfile->iterm_decay_time[PID_YAW] = value;
    tvPid.itermDecayRate[PID_YAW] = pidItermDecayRate(value);
}

int get_ADJUSTMENT_TV_ITERM_RELAX_ROLL(void)
{
    return currentTvPidProfile->iterm_relax[PID_ROLL];
}

void set_ADJUSTMENT_TV_ITERM_RELAX_ROLL(int value)
{
    currentTvPidProfile->iterm_relax[PID_ROLL] = value;
    pt1FilterUpdate(&tvPid.relaxFilter[PID_ROLL], pidItermRelaxCutoff(value), pidGetPidFrequency());
}

int get_ADJUSTMENT_TV_ITERM_RELAX_PITCH(void)
{
    return currentTvPidProfile->iterm_relax[PID_PITCH];
}

void set_ADJUSTMENT_TV_ITERM_RELAX_PITCH(int value)
{
    currentTvPidProfile->iterm_relax[PID_PITCH] = value;
    pt1FilterUpdate(&tvPid.relaxFilter[PID_PITCH], pidItermRelaxCutoff(value), pidGetPidFrequency());
}

int get_ADJUSTMENT_TV_ITERM_RELAX_YAW(void)
{
    return currentTvPidProfile->iterm_relax[PID_YAW];
}

void set_ADJUSTMENT_TV_ITERM_RELAX_YAW(int value)
{
    currentTvPidProfile->iterm_relax[PID_YAW] = value;
    pt1FilterUpdate(&tvPid.relaxFilter[PID_YAW], pidItermRelaxCutoff(value), pidGetPidFrequency());
}


int get_ADJUSTMENT_TV_ROLL_P_GAIN(void)
{
    return currentTvPidProfile->pid[PID_ROLL].P;
}

void set_ADJUSTMENT_TV_ROLL_P_GAIN(int value)
{
    currentTvPidProfile->pid[PID_ROLL].P = value;
    tvPid.coef[PID_ROLL].Kp = ROLL_P_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_ROLL_I_GAIN(void)
{
    return currentTvPidProfile->pid[PID_ROLL].I;
}

void set_ADJUSTMENT_TV_ROLL_I_GAIN(int value)
{
    currentTvPidProfile->pid[PID_ROLL].I = value;
    tvPid.coef[PID_ROLL].Ki = ROLL_I_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_ROLL_D_GAIN(void)
{
    return currentTvPidProfile->pid[PID_ROLL].D;
}

void set_ADJUSTMENT_TV_ROLL_D_GAIN(int value)
{
    currentTvPidProfile->pid[PID_ROLL].D = value;
    tvPid.coef[PID_ROLL].Kd = ROLL_D_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_ROLL_F_GAIN(void)
{
    return currentTvPidProfile->pid[PID_ROLL].F;
}

void set_ADJUSTMENT_TV_ROLL_F_GAIN(int value)
{
    currentTvPidProfile->pid[PID_ROLL].F = value;
    tvPid.coef[PID_ROLL].Kf = ROLL_F_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_ROLL_B_GAIN(void)
{
    return currentTvPidProfile->pid[PID_ROLL].B;
}

void set_ADJUSTMENT_TV_ROLL_B_GAIN(int value)
{
    currentTvPidProfile->pid[PID_ROLL].B = value;
    tvPid.coef[PID_ROLL].Kb = ROLL_B_TERM_SCALE * value;
}


int get_ADJUSTMENT_TV_PITCH_P_GAIN(void)
{
    return currentTvPidProfile->pid[PID_PITCH].P;
}

void set_ADJUSTMENT_TV_PITCH_P_GAIN(int value)
{
    currentTvPidProfile->pid[PID_PITCH].P = value;
    tvPid.coef[PID_PITCH].Kp = PITCH_P_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_PITCH_I_GAIN(void)
{
    return currentTvPidProfile->pid[PID_PITCH].I;
}

void set_ADJUSTMENT_TV_PITCH_I_GAIN(int value)
{
    currentTvPidProfile->pid[PID_PITCH].I = value;
    tvPid.coef[PID_PITCH].Ki = PITCH_I_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_PITCH_D_GAIN(void)
{
    return currentTvPidProfile->pid[PID_PITCH].D;
}

void set_ADJUSTMENT_TV_PITCH_D_GAIN(int value)
{
    currentTvPidProfile->pid[PID_PITCH].D = value;
    tvPid.coef[PID_PITCH].Kd = PITCH_D_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_PITCH_F_GAIN(void)
{
    return currentTvPidProfile->pid[PID_PITCH].F;
}

void set_ADJUSTMENT_TV_PITCH_F_GAIN(int value)
{
    currentTvPidProfile->pid[PID_PITCH].F = value;
    tvPid.coef[PID_PITCH].Kf = PITCH_F_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_PITCH_B_GAIN(void)
{
    return currentTvPidProfile->pid[PID_PITCH].B;
}

void set_ADJUSTMENT_TV_PITCH_B_GAIN(int value)
{
    currentTvPidProfile->pid[PID_PITCH].B = value;
    tvPid.coef[PID_PITCH].Kb = PITCH_B_TERM_SCALE * value;
}


int get_ADJUSTMENT_TV_YAW_P_GAIN(void)
{
    return currentTvPidProfile->pid[PID_YAW].P;
}

void set_ADJUSTMENT_TV_YAW_P_GAIN(int value)
{
    currentTvPidProfile->pid[PID_YAW].P = value;
    tvPid.coef[PID_YAW].Kp = YAW_P_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_YAW_I_GAIN(void)
{
    return currentTvPidProfile->pid[PID_YAW].I;
}

void set_ADJUSTMENT_TV_YAW_I_GAIN(int value)
{
    currentTvPidProfile->pid[PID_YAW].I = value;
    tvPid.coef[PID_YAW].Ki = YAW_I_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_YAW_D_GAIN(void)
{
    return currentTvPidProfile->pid[PID_YAW].D;
}

void set_ADJUSTMENT_TV_YAW_D_GAIN(int value)
{
    currentTvPidProfile->pid[PID_YAW].D = value;
    tvPid.coef[PID_YAW].Kd = YAW_D_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_YAW_F_GAIN(void)
{
    return currentTvPidProfile->pid[PID_YAW].F;
}

void set_ADJUSTMENT_TV_YAW_F_GAIN(int value)
{
    currentTvPidProfile->pid[PID_YAW].F = value;
    tvPid.coef[PID_YAW].Kf = YAW_F_TERM_SCALE * value;
}

int get_ADJUSTMENT_TV_YAW_B_GAIN(void)
{
    return currentTvPidProfile->pid[PID_YAW].B;
}

void set_ADJUSTMENT_TV_YAW_B_GAIN(int value)
{
    currentTvPidProfile->pid[PID_YAW].B = value;
    tvPid.coef[PID_YAW].Kb = YAW_B_TERM_SCALE * value;
}


static void tvPidInitFilters(const tvPidProfile_t *profile)
{
    const float freq = pidGetPidFrequency();

    for (int i = 0; i < PID_AXIS_COUNT; i++) {
        lowpassFilterInit(&tvPid.gyrorFilter[i], LPF_1ST_ORDER, profile->gyro_cutoff[i], freq, LPF_UPDATE);
        difFilterInit(&tvPid.dtermFilter[i], profile->dterm_cutoff[i], freq);
        difFilterInit(&tvPid.btermFilter[i], profile->bterm_cutoff[i], freq);
        pt1FilterInit(&tvPid.relaxFilter[i], 1, freq);
    }
}

void tvPidLoadProfile(const tvPidProfile_t *profile)
{
    // PID not initialised yet
    if (pidGetPidFrequency() <= 0)
        return;

    const float freq = pidGetPidFrequency();

    // Live per-axis P/I/D/F scale - applied at the point of use
    // (tvPidApplyAxis), not baked into tvPid.coef[], so it stays correct
    // regardless of which gain adjustment (including this one) last touched
    // the coefficients.
    for (int i = 0; i < PID_AXIS_COUNT; i++)
        tvPid.masterGain[i] = constrain(profile->master_gain[i], MASTER_GAIN_MIN, MASTER_GAIN_MAX) * 0.01f;

    // Optional per-axis curve that further scales master gain by |stick deflection|,
    // from the same gain-curve pool as the main loop (pidGetGainCurveScale)
    for (int i = 0; i < PID_AXIS_COUNT; i++)
        tvPid.gainCurveIndex[i] = profile->gain_curve[i];

    tvPid.coef[PID_ROLL].Kp = ROLL_P_TERM_SCALE * profile->pid[PID_ROLL].P;
    tvPid.coef[PID_ROLL].Ki = ROLL_I_TERM_SCALE * profile->pid[PID_ROLL].I;
    tvPid.coef[PID_ROLL].Kd = ROLL_D_TERM_SCALE * profile->pid[PID_ROLL].D;
    tvPid.coef[PID_ROLL].Kf = ROLL_F_TERM_SCALE * profile->pid[PID_ROLL].F;
    tvPid.coef[PID_ROLL].Kb = ROLL_B_TERM_SCALE * profile->pid[PID_ROLL].B;

    tvPid.coef[PID_PITCH].Kp = PITCH_P_TERM_SCALE * profile->pid[PID_PITCH].P;
    tvPid.coef[PID_PITCH].Ki = PITCH_I_TERM_SCALE * profile->pid[PID_PITCH].I;
    tvPid.coef[PID_PITCH].Kd = PITCH_D_TERM_SCALE * profile->pid[PID_PITCH].D;
    tvPid.coef[PID_PITCH].Kf = PITCH_F_TERM_SCALE * profile->pid[PID_PITCH].F;
    tvPid.coef[PID_PITCH].Kb = PITCH_B_TERM_SCALE * profile->pid[PID_PITCH].B;

    tvPid.coef[PID_YAW].Kp = YAW_P_TERM_SCALE * profile->pid[PID_YAW].P;
    tvPid.coef[PID_YAW].Ki = YAW_I_TERM_SCALE * profile->pid[PID_YAW].I;
    tvPid.coef[PID_YAW].Kd = YAW_D_TERM_SCALE * profile->pid[PID_YAW].D;
    tvPid.coef[PID_YAW].Kf = YAW_F_TERM_SCALE * profile->pid[PID_YAW].F;
    tvPid.coef[PID_YAW].Kb = YAW_B_TERM_SCALE * profile->pid[PID_YAW].B;

    for (int i = 0; i < PID_AXIS_COUNT; i++)
        tvPid.errorLimit[i] = profile->error_limit[i];

    // Per-axis exponential I-term decay rate
    for (int i = 0; i < PID_AXIS_COUNT; i++)
        tvPid.itermDecayRate[i] = pidItermDecayRate(profile->iterm_decay_time[i]);

    // Max I-term decay speed in degs/s (linear decay)
    tvPid.itermDecayLimit = (profile->iterm_decay_limit) ? profile->iterm_decay_limit : 3600;

    for (int i = 0; i < PID_AXIS_COUNT; i++) {
        filterUpdate(&tvPid.gyrorFilter[i], profile->gyro_cutoff[i], freq);
        difFilterUpdate(&tvPid.dtermFilter[i], profile->dterm_cutoff[i], freq);
        difFilterUpdate(&tvPid.btermFilter[i], profile->bterm_cutoff[i], freq);
    }

    // Always on for roll, pitch and yaw, like the main loop
    for (int i = 0; i < PID_AXIS_COUNT; i++) {
        pt1FilterUpdate(&tvPid.relaxFilter[i], pidItermRelaxCutoff(profile->iterm_relax[i]), freq);
        tvPid.itermRelaxLevel[i] = constrain(profile->iterm_relax_level[i], 10, 250);
    }
}

void tvPidInit(const tvPidProfile_t *profile)
{
    tvPidReset();
    tvPidInitFilters(profile);
    tvPidLoadProfile(profile);
}


static float tvApplyItermRelax(int axis, float itermError, float setpoint)
{
    const float setpointLpf = pt1FilterApply(&tvPid.relaxFilter[axis], setpoint);
    const float setpointHpf = setpoint - setpointLpf;
    const float itermRelaxFactor = MAX(0, 1.0f - fabsf(setpointHpf) / tvPid.itermRelaxLevel[axis]);

    itermError *= itermRelaxFactor;

    return itermError;
}

static void tvPidApplyAxis(uint8_t axis)
{
    // Reuse this tick's final main-loop setpoint (post rates-curve, post any
    // leveling-mode shaping). Only correct because tvPidController() is called
    // after pidController() within the same TASK_PID tick -- see fc/core.c.
    // Reverse flight (4D): rebuilt from its parts with the gimbal's own stick sign,
    // which follows the thrust rather than the motion (see the PID sum below).
    // The same as pidGetSetpoint() with normal throttle.
    const float stick = pidGetStickSetpoint(axis);
    float setpoint = pidGetLevelingSetpoint(axis) + stick * reverseFlightGetVectorStickSign(axis);

    // Independent attitude/heading hold for this loop only (BOXTVHOLD) -- see
    // tv_hold.c. Skipped while a safety mode is driving the main loop's setpoint
    // (ANGLE/GPS-rescue/failsafe/loiter/RTH all force it to an already-leveled
    // value there, same priority pidApplySetpoint() gives them in pid.c) so TV
    // hold's own stale quaternion target never fights a safety recovery.
    if (!FLIGHT_MODE(ANGLE_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE | LOITER_MODE | RTH_MODE)) {
        setpoint = tvHoldApply(axis, setpoint);
    }

    // No mixer rule drives this axis, so there is nothing to stabilize: output zero instead of
    // integrating I that no actuator can act on (e.g. roll on a pitch/yaw nozzle). After the
    // hold call above, which must still run for every axis -- it does its shared work on roll.
    if (!tvPidAxisDriven(axis)) {
        memset(&tvPid.data[axis], 0, sizeof(tvPid.data[axis]));
        return;
    }

    // Gyro rate through the TV loop's own filter, independent of the main loop
    const float gyroRate = filterApply(&tvPid.gyrorFilter[axis], gyro.gyroADCf[axis]);

    const float errorRate = setpoint - gyroRate;

    const float masterGain = tvPid.masterGain[axis] * pidGetGainCurveScale(tvPid.gainCurveIndex[axis], axis);

  //// P-term

    tvPid.data[axis].P = tvPid.coef[axis].Kp * masterGain * errorRate;

  //// D-term (gyro only)

    const float dTerm = difFilterApply(&tvPid.dtermFilter[axis], -gyroRate);
    tvPid.data[axis].D = tvPid.coef[axis].Kd * masterGain * dTerm;

  //// I-term

    const float itermErrorRate = tvApplyItermRelax(axis, errorRate, setpoint);

    const bool saturation = (tvPidAxisSaturated(axis) && tvPid.data[axis].axisError * itermErrorRate > 0);

    // PASSTHROUGH zeroes the TV mixer inputs (mixer.c), and with bidirectional (4D) throttle
    // MANUAL drives them from the sticks, so the nozzle is not tracking this setpoint: hold the
    // accumulation, as pid.c does for the main loop, or the wound-up I steps the nozzle on
    // switching back. Decay below still applies.
    const bool bypassed = mixerVectorBypassed();

    // Reverse flight (4D): hold I while there is too little thrust for the gimbal to act on,
    // and start again when the motor reverses, as its torque and the gimbal's effect do.
    const bool reverseHold = fabsf(reverseFlightGetVectorFactor()) < REVERSE_FLIGHT_ITERM_HOLD;
    if (reverseFlightJustReversed()) {
        tvPid.data[axis].axisError = 0;
    }

    const float itermDelta = (saturation || bypassed || reverseHold) ? 0 : itermErrorRate * pidGetDT();

    tvPid.data[axis].axisError = limitf(tvPid.data[axis].axisError + itermDelta, tvPid.errorLimit[axis]);
    tvPid.data[axis].I = tvPid.coef[axis].Ki * masterGain * tvPid.data[axis].axisError;

    // An axis that is actually holding a frozen attitude target bleeds I at a small fraction of
    // the normal rate instead of the full rate -- a full-rate decay erodes the I a sustained hold
    // needs against a persistent disturbance (the correction "gives up" after a couple of
    // seconds), while no decay at all would leave stale I parking the nozzle off-center forever.
    // Same reasoning as pid.c's ATT HOLD handling.
    //
    // Decay is suspended altogether while a leveling layer shapes this axis's setpoint
    // (ANGLE/failsafe/loiter/RTH on roll and pitch, the acro trainer while it limits), the same
    // policy as the main loop: the leveled setpoint needs a sustained I against a persistent
    // disturbance, and both loops follow the same setpoint, so they should bleed I the same way.
    // On the ground it decays at the normal rate whatever the mode, so the nozzle cannot wind
    // up before takeoff (I still accumulates here, unlike the main loop).
    const bool onGround = !isAirborne();

    bool trainerLimitingThisAxis = false;
#ifdef USE_ACRO_TRAINER
    trainerLimitingThisAxis = FLIGHT_MODE(TRAINER_MODE) && acroTrainerIsLimiting(axis);
#endif

    const bool levelingModeShapingThisAxis = trainerLimitingThisAxis
        || (axis != FD_YAW && FLIGHT_MODE(ANGLE_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE | LOITER_MODE | RTH_MODE));

    if (!levelingModeShapingThisAxis || onGround) {
        const float decayScale = onGround ? 1.0f : tvHoldIDecayScale(axis);
        const float errorDecay = limitf(tvPid.data[axis].axisError * tvPid.itermDecayRate[axis] * decayScale, tvPid.itermDecayLimit * decayScale);
        tvPid.data[axis].axisError -= errorDecay * pidGetDT();
    }

  //// Feedforward

    tvPid.data[axis].F = tvPid.coef[axis].Kf * masterGain * setpoint;

  //// Feedforward Boost (FF Derivative)

    const float bTerm = difFilterApply(&tvPid.btermFilter[axis], setpoint);
    tvPid.data[axis].B = tvPid.coef[axis].Kb * bTerm;

  //// PID Sum

    tvPid.data[axis].pidSum = tvPid.data[axis].P + tvPid.data[axis].I + tvPid.data[axis].D +
                               tvPid.data[axis].F + tvPid.data[axis].B;

    // Reverse flight (4D): the gimbal's push reverses with the thrust and fades out as the
    // thrust passes through zero (flight/reverse_flight.c). The stick part of the setpoint
    // was turned with the same sign, so the stick tilts the gimbal as forward and only the
    // gyro's correction reverses; while the factor fades, put back the stick's feedforward
    // it took away (as pid.c does, also in ANGLE). With reverse_*_stick ON the stick reverses with the
    // thrust, and is put back in the direction the gimbal works. Factor 1 and no stick
    // feed with normal throttle.
    const float vector = reverseFlightGetVectorFactor();
    tvPid.data[axis].pidSum = tvPid.data[axis].pidSum * vector +
                              (1.0f - fabsf(vector)) * tvPid.coef[axis].Kf * masterGain *
                              pidGetStickFeedSetpoint(axis) *
                              reverseFlightGetVectorStickSign(axis) * reverseFlightGetVectorSign();
}

void tvPidController(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);

    tvPidApplyAxis(PID_ROLL);
    tvPidApplyAxis(PID_PITCH);
    tvPidApplyAxis(PID_YAW);
}
