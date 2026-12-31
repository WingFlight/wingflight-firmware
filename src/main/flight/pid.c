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

#include "build/build_config.h"
#include "build/debug.h"

#include "common/axis.h"
#include "common/filter.h"

#include "config/config_reset.h"

#include "pg/pg.h"
#include "pg/pid.h"
#include "pg/adjustments.h"
#include "pg/pg_ids.h"

#include "drivers/pwm_output.h"
#include "drivers/dshot_command.h"
#include "drivers/sound_beeper.h"
#include "drivers/time.h"

#include "sensors/acceleration.h"
#include "sensors/battery.h"
#include "sensors/gyro.h"

#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_rates.h"
#include "fc/runtime_config.h"

#include "flight/airborne.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/trainer.h"
#include "flight/leveling.h"
#include "flight/atthold.h"
#include "flight/damped_lock.h"
#include "flight/hold_engine.h"
#include "flight/position.h"
#include "flight/reverse_flight.h"
#include "flight/rpm_filter.h"
#include "flight/setpoint.h"
#include "flight/speed_atten.h"

#include "io/gps.h"

#include "pid.h"

STATIC_UNIT_TESTED FAST_DATA_ZERO_INIT pidData_t pid;



/*
 * Base mode: DAMPED
 *
 * With no MANUAL, PASSTHROUGH or leveling mode active the aircraft flies DAMPED: the stick moves
 * the surface through the throw (getThrowSetpoint()), and the gyro only damps rotation, P on the
 * gyro and D, capped by gyro_authority. No I, so trims and flaps work as on an aircraft without a
 * gyro.
 *
 * The rate loop (stick or leveling as a rate command, P/I/D/F/B) runs under the leveling modes.
 */

// The F gain as the rate loop's feedforward match, 0..PID_F_GAIN_MAX percent as a fraction
static float pidFeedforwardMatch(uint16_t value)
{
    return MIN(value, PID_F_GAIN_MAX) * 0.01f;
}

// True where the setpoint is a rate command and the loop is closed on it: roll and pitch under
// ANGLE and the modes leveling with it (failsafe, GPS rescue, LOITER, RTH), whose setpoint is the
// leveling loop's rate. Everywhere else the axis is DAMPED.
bool pidRateAxis(int axis)
{
#ifdef USE_ACC
    if (axis != FD_YAW && FLIGHT_MODE(ANGLE_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE | LOITER_MODE | RTH_MODE))
        return true;
#else
    UNUSED(axis);
#endif

    return false;
}

// P and I on: leveling (pidRateAxis()), and, on top of DAMPED, an ATT HOLD axis that
// is holding and the acro trainer while it limits, which close their own loop on their error.
static float pidClosedLoopTarget(int axis)
{
    if (pidRateAxis(axis))
        return 1.0f;

#ifdef USE_ACC
    if (FLIGHT_MODE(ATTHOLD_MODE) && attHoldIsHolding(axis))
        return 1.0f;
#endif
#ifdef USE_ACRO_TRAINER
    if (FLIGHT_MODE(TRAINER_MODE) && acroTrainerIsLimiting(axis))
        return 1.0f;
#endif

    return 0.0f;
}

// Share of the commanded rotation in use (see updateCommandedRate()): none in the leveling modes
static float commandedWeightTarget(void)
{
    return FLIGHT_MODE(ANGLE_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE | LOITER_MODE | RTH_MODE) ? 0.0f : 1.0f;
}

// Kf in use, per deg/s: the throw at the full-stick rate. In the rate loop scaled by the feedforward
// match (the F gain); in DAMPED exactly the throw, so with the throw setpoint F is the throw
// shape times stick_throw whatever the gains. Faded with the stick path between the two.
static float pidAxisKf(int axis)
{
    const float throwPerRate = getStickThrow(axis) / getSetpointFullRate(axis);
    const float blend = pid.rateBlend[axis];

    return throwPerRate * (1.0f + (pid.coef[axis].Kf - 1.0f) * blend);
}

//// Access functions

float pidGetDT(void)
{
    return pid.dT;
}

float pidGetPidFrequency(void)
{
    return pid.freq;
}

float pidGetSetpoint(int axis)
{
    return pid.data[axis].setPoint;
}

// The pilot's rate command in the stick's own sense, before reverse flight turns it into
// the aircraft's frame. Zero in the leveling modes that take the stick as an angle
// (ANGLE, failsafe, GPS), where there is no stick rate.
float pidGetStickSetpoint(int axis)
{
    return pid.data[axis].stickSetPoint;
}

// The pilot's rate command in the stick's own sense, also in ANGLE: what the stick feed
// puts back while a reverse flight factor fades (reverseFlightStickFeed()).
float pidGetStickFeedSetpoint(int axis)
{
    return pid.data[axis].stickFeedSetPoint;
}

// What the leveling/hold layers add to the stick's rate command, in the aircraft's frame:
// the final setpoint without the stick part. Lets the thrust vector loop rebuild the
// setpoint with its own stick sign (tv_pid.c).
float pidGetLevelingSetpoint(int axis)
{
    return pid.data[axis].setPoint - pid.data[axis].stickSetPoint * reverseFlightGetStickSign(axis);
}

// Reverse flight (4D): the loop output is scaled by the factor, which reverses and fades
// the correction, and the stick part of the setpoint has already been turned by the
// factor's sign (pidApplySetpoint()), so with the factor at +-1 the stick moves the
// surface exactly as forward and only the gyro works the other way round. While the
// factor fades (stopping, the handover, gliding slowly) the gyro fades with it, but the
// stick must not: put back the part of the stick's feedforward the factor took away.
// With reverse_*_stick ON the stick works in the aircraft's frame: put it back in the
// direction the surface works (the held sign), so the stick keeps its throw in the
// handover and the aircraft still answers it the same way. In ANGLE the stick sets an
// angle, and the leveling fades with the factor: put back the stick's rate command, so
// the stick still moves the surfaces while the leveling can't act.
static float reverseFlightStickFeed(uint8_t axis, float factor, float kf)
{
    return (1.0f - fabsf(factor)) * kf * pid.data[axis].stickFeedSetPoint *
           reverseFlightGetStickSign(axis) * reverseFlightGetAxisSign(axis);
}

float pidGetOutput(int axis)
{
    return pid.data[axis].pidSum;
}

// The F-term's surface command for a rate on this axis, without TPA/SPA attenuation and without
// any gyro correction (pidAxisKf() in the base mode flown now). leveling.c's bench check uses it.
float pidGetFeedforward(int axis, float rate)
{
    return pidAxisKf(axis) * rate;
}

const pidAxisData_t * pidGetAxisData(void)
{
    return pid.data;
}

void INIT_CODE pidReset(void)
{
    memset(pid.data, 0, sizeof(pid.data));
    memset(pid.reverseTrim, 0, sizeof(pid.reverseTrim));
    memset(pid.commandedRate, 0, sizeof(pid.commandedRate));

    memset(pid.snapAboveTime, 0, sizeof(pid.snapAboveTime));
    pid.snapActive = false;
    pid.snapFade = 0;
    pid.snapRelax = 0;
}

void INIT_CODE pidResetAxisError(int axis)
{
    pid.data[axis].I = 0;
    pid.data[axis].axisError = 0;
}

void INIT_CODE pidResetAxisErrors(void)
{
    for (int axis = 0; axis < 3; axis++) {
        pid.data[axis].I = 0;
        pid.data[axis].axisError = 0;
    }
}


// Exponential I-term decay rate (1/s) for a decay time constant in 0.01 s. Clamped because MSP
// writes and CLI array values are not range-checked. Shared with the thrust-vector loop.
float pidItermDecayRate(uint8_t decayTime)
{
    return 100.0f / constrain(decayTime, ITERM_DECAY_TIME_MIN, ITERM_DECAY_TIME_MAX);
}

// I-term relax setpoint filter cutoff (Hz) for an I-term relax score. A lower cutoff
// treats more of each stick move as "fast" and suppresses I build-up for longer, so less
// bounce-back. Score 5 (default) is the long-standing 10 Hz; 5-9 cover the 10-5 Hz range wing
// pilots actually tune in, one Hz per step. The score is clamped because MSP writes and CLI array
// values are not range-checked. Shared with the thrust-vector loop.
uint8_t pidItermRelaxCutoff(uint8_t score)
{
    static const uint8_t cutoffHz[ITERM_RELAX_MAX] = { 50, 30, 20, 15, 10, 8, 7, 6, 5, 3 };

    return cutoffHz[constrain(score, ITERM_RELAX_MIN, ITERM_RELAX_MAX) - 1];
}


//// Adjustment functions

int get_ADJUSTMENT_PID_PROFILE(void)
{
    return getCurrentPidProfileIndex() + 1;
}

void set_ADJUSTMENT_PID_PROFILE(int value)
{
    changePidProfile(value - 1);
}

int get_ADJUSTMENT_MASTER_GAIN_PITCH(void)
{
    return currentPidProfile->master_gain[PID_PITCH];
}

void set_ADJUSTMENT_MASTER_GAIN_PITCH(int value)
{
    currentPidProfile->master_gain[PID_PITCH] = value;
    pid.masterGain[PID_PITCH] = value * 0.01f;
}

int get_ADJUSTMENT_MASTER_GAIN_ROLL(void)
{
    return currentPidProfile->master_gain[PID_ROLL];
}

void set_ADJUSTMENT_MASTER_GAIN_ROLL(int value)
{
    currentPidProfile->master_gain[PID_ROLL] = value;
    pid.masterGain[PID_ROLL] = value * 0.01f;
}

int get_ADJUSTMENT_MASTER_GAIN_YAW(void)
{
    return currentPidProfile->master_gain[PID_YAW];
}

void set_ADJUSTMENT_MASTER_GAIN_YAW(int value)
{
    currentPidProfile->master_gain[PID_YAW] = value;
    pid.masterGain[PID_YAW] = value * 0.01f;
}

int get_ADJUSTMENT_ITERM_DECAY_TIME_ROLL(void)
{
    return currentPidProfile->iterm_decay_time[PID_ROLL];
}

void set_ADJUSTMENT_ITERM_DECAY_TIME_ROLL(int value)
{
    currentPidProfile->iterm_decay_time[PID_ROLL] = value;
    pid.itermDecayRate[PID_ROLL] = pidItermDecayRate(value);
}

int get_ADJUSTMENT_ITERM_DECAY_TIME_PITCH(void)
{
    return currentPidProfile->iterm_decay_time[PID_PITCH];
}

void set_ADJUSTMENT_ITERM_DECAY_TIME_PITCH(int value)
{
    currentPidProfile->iterm_decay_time[PID_PITCH] = value;
    pid.itermDecayRate[PID_PITCH] = pidItermDecayRate(value);
}

int get_ADJUSTMENT_ITERM_DECAY_TIME_YAW(void)
{
    return currentPidProfile->iterm_decay_time[PID_YAW];
}

void set_ADJUSTMENT_ITERM_DECAY_TIME_YAW(int value)
{
    currentPidProfile->iterm_decay_time[PID_YAW] = value;
    pid.itermDecayRate[PID_YAW] = pidItermDecayRate(value);
}

int get_ADJUSTMENT_ITERM_RELAX_ROLL(void)
{
    return currentPidProfile->iterm_relax[PID_ROLL];
}

void set_ADJUSTMENT_ITERM_RELAX_ROLL(int value)
{
    currentPidProfile->iterm_relax[PID_ROLL] = value;
    pt1FilterUpdate(&pid.relaxFilter[PID_ROLL], pidItermRelaxCutoff(value), pid.freq);
}

int get_ADJUSTMENT_ITERM_RELAX_PITCH(void)
{
    return currentPidProfile->iterm_relax[PID_PITCH];
}

void set_ADJUSTMENT_ITERM_RELAX_PITCH(int value)
{
    currentPidProfile->iterm_relax[PID_PITCH] = value;
    pt1FilterUpdate(&pid.relaxFilter[PID_PITCH], pidItermRelaxCutoff(value), pid.freq);
}

int get_ADJUSTMENT_ITERM_RELAX_YAW(void)
{
    return currentPidProfile->iterm_relax[PID_YAW];
}

void set_ADJUSTMENT_ITERM_RELAX_YAW(int value)
{
    currentPidProfile->iterm_relax[PID_YAW] = value;
    pt1FilterUpdate(&pid.relaxFilter[PID_YAW], pidItermRelaxCutoff(value), pid.freq);
}

int get_ADJUSTMENT_PITCH_P_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].P;
}

void set_ADJUSTMENT_PITCH_P_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].P = value;
    pid.coef[PID_PITCH].Kp = PITCH_P_TERM_SCALE * value;
}

int get_ADJUSTMENT_ROLL_P_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].P;
}

void set_ADJUSTMENT_ROLL_P_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].P = value;
    pid.coef[PID_ROLL].Kp = ROLL_P_TERM_SCALE * value;
}

int get_ADJUSTMENT_YAW_P_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].P;
}

void set_ADJUSTMENT_YAW_P_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].P = value;
    pid.coef[PID_YAW].Kp = YAW_P_TERM_SCALE * value;
}

int get_ADJUSTMENT_PITCH_I_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].I;
}

void set_ADJUSTMENT_PITCH_I_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].I = value;
    pid.coef[PID_PITCH].Ki = PITCH_I_TERM_SCALE * value;
}

int get_ADJUSTMENT_ROLL_I_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].I;
}

void set_ADJUSTMENT_ROLL_I_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].I = value;
    pid.coef[PID_ROLL].Ki = ROLL_I_TERM_SCALE * value;
}

int get_ADJUSTMENT_YAW_I_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].I;
}

void set_ADJUSTMENT_YAW_I_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].I = value;
    pid.coef[PID_YAW].Ki = YAW_I_TERM_SCALE * value;
}

int get_ADJUSTMENT_PITCH_D_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].D;
}

void set_ADJUSTMENT_PITCH_D_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].D = value;
    pid.coef[PID_PITCH].Kd = PITCH_D_TERM_SCALE * value;
}

int get_ADJUSTMENT_ROLL_D_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].D;
}

void set_ADJUSTMENT_ROLL_D_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].D = value;
    pid.coef[PID_ROLL].Kd = ROLL_D_TERM_SCALE * value;
}

int get_ADJUSTMENT_YAW_D_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].D;
}

void set_ADJUSTMENT_YAW_D_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].D = value;
    pid.coef[PID_YAW].Kd = YAW_D_TERM_SCALE * value;
}

int get_ADJUSTMENT_PITCH_F_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].F;
}

void set_ADJUSTMENT_PITCH_F_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].F = value;
    pid.coef[PID_PITCH].Kf = pidFeedforwardMatch(value);
}

int get_ADJUSTMENT_ROLL_F_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].F;
}

void set_ADJUSTMENT_ROLL_F_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].F = value;
    pid.coef[PID_ROLL].Kf = pidFeedforwardMatch(value);
}

int get_ADJUSTMENT_YAW_F_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].F;
}

void set_ADJUSTMENT_YAW_F_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].F = value;
    pid.coef[PID_YAW].Kf = pidFeedforwardMatch(value);
}

int get_ADJUSTMENT_PITCH_B_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].B;
}

void set_ADJUSTMENT_PITCH_B_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].B = value;
    pid.coef[PID_PITCH].Kb = PITCH_B_TERM_SCALE * value;
}

int get_ADJUSTMENT_ROLL_B_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].B;
}

void set_ADJUSTMENT_ROLL_B_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].B = value;
    pid.coef[PID_ROLL].Kb = ROLL_B_TERM_SCALE * value;
}

int get_ADJUSTMENT_YAW_B_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].B;
}

void set_ADJUSTMENT_YAW_B_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].B = value;
    pid.coef[PID_YAW].Kb = YAW_B_TERM_SCALE * value;
}


int get_ADJUSTMENT_PITCH_GYRO_CUTOFF(void)
{
    return currentPidProfile->gyro_cutoff[PID_PITCH];
}

void set_ADJUSTMENT_PITCH_GYRO_CUTOFF(int value)
{
    currentPidProfile->gyro_cutoff[PID_PITCH] = value;
    filterUpdate(&pid.gyrorFilter[PID_PITCH], value, pid.freq);
}

int get_ADJUSTMENT_ROLL_GYRO_CUTOFF(void)
{
    return currentPidProfile->gyro_cutoff[PID_ROLL];
}

void set_ADJUSTMENT_ROLL_GYRO_CUTOFF(int value)
{
    currentPidProfile->gyro_cutoff[PID_ROLL] = value;
    filterUpdate(&pid.gyrorFilter[PID_ROLL], value, pid.freq);
}

int get_ADJUSTMENT_YAW_GYRO_CUTOFF(void)
{
    return currentPidProfile->gyro_cutoff[PID_YAW];
}

void set_ADJUSTMENT_YAW_GYRO_CUTOFF(int value)
{
    currentPidProfile->gyro_cutoff[PID_YAW] = value;
    filterUpdate(&pid.gyrorFilter[PID_YAW], value, pid.freq);
}

int get_ADJUSTMENT_PITCH_DTERM_CUTOFF(void)
{
    return currentPidProfile->dterm_cutoff[PID_PITCH];
}

void set_ADJUSTMENT_PITCH_DTERM_CUTOFF(int value)
{
    currentPidProfile->dterm_cutoff[PID_PITCH] = value;
    difFilterUpdate(&pid.dtermFilter[PID_PITCH], value, pid.freq);
}

int get_ADJUSTMENT_ROLL_DTERM_CUTOFF(void)
{
    return currentPidProfile->dterm_cutoff[PID_ROLL];
}

void set_ADJUSTMENT_ROLL_DTERM_CUTOFF(int value)
{
    currentPidProfile->dterm_cutoff[PID_ROLL] = value;
    difFilterUpdate(&pid.dtermFilter[PID_ROLL], value, pid.freq);
}

int get_ADJUSTMENT_YAW_DTERM_CUTOFF(void)
{
    return currentPidProfile->dterm_cutoff[PID_YAW];
}

void set_ADJUSTMENT_YAW_DTERM_CUTOFF(int value)
{
    currentPidProfile->dterm_cutoff[PID_YAW] = value;
    difFilterUpdate(&pid.dtermFilter[PID_YAW], value, pid.freq);
}


//// Internal functions

static void INIT_CODE pidSetLooptime(uint32_t pidLooptime)
{
    pid.dT = pidLooptime * 1e-6f;
    pid.freq = 1.0f / pid.dT;

#ifdef USE_DSHOT
    dshotSetPidLoopTime(pidLooptime);
#endif
}

static void INIT_CODE pidInitFilters(const pidProfile_t *pidProfile)
{
    // PID Filters
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        lowpassFilterInit(&pid.gyrorFilter[i], LPF_1ST_ORDER, pidProfile->gyro_cutoff[i], pid.freq, LPF_UPDATE);
        difFilterInit(&pid.dtermFilter[i], pidProfile->dterm_cutoff[i], pid.freq);
        difFilterInit(&pid.btermFilter[i], pidProfile->bterm_cutoff[i], pid.freq);
        pt1FilterInit(&pid.relaxFilter[i], 1, pid.freq);
    }
    pt1FilterInit(&pid.crossAxisRelaxFilter, 1, pid.freq);

    // Vario for the prop-hang test: 1 s time constant (see updatePropHangRelax)
    pt1FilterInit(&pid.propHangVarioFilter, 1.0f / (2.0f * M_PIf), pid.freq);
}

void INIT_CODE pidLoadProfile(const pidProfile_t *pidProfile)
{
    // PID not initialised yet
    if (pid.dT == 0)
      return;

    // PID algorithm
    pid.pidMode = pidProfile->pid_mode;

    // Live per-axis P/I/D scale - applied at the point of use
    // (pidApplyMode0/1), not baked into pid.coef[], so it stays correct
    // regardless of which gain adjustment (including this one) last touched
    // the coefficients.
    for (int i = 0; i < PID_AXIS_COUNT; i++)
        pid.masterGain[i] = constrain(pidProfile->master_gain[i], MASTER_GAIN_MIN, MASTER_GAIN_MAX) * 0.01f;

    // Optional per-axis curve that further scales master gain by |stick deflection|
    for (int i = 0; i < PID_AXIS_COUNT; i++)
        pid.gainCurveIndex[i] = pidProfile->gain_curve[i];

    // Fixed-wing throttle-based gain attenuation: baseline gain plus an
    // optional shaping curve, mirroring master_gain + gain_curve
    pid.fwTpaGain = pidProfile->fw_tpa_gain * 0.01f;
    pid.fwTpaCurveIndex = pidProfile->fw_tpa_curve;

    // GPS speed attenuation (separate per-profile storage, see fwSpaConfig_t)
    speedAttenInit(fwSpaConfigs(getCurrentPidProfileIndex()), pid.freq);

    // Roll axis
    pid.coef[PID_ROLL].Kp = ROLL_P_TERM_SCALE * pidProfile->pid[PID_ROLL].P;
    pid.coef[PID_ROLL].Ki = ROLL_I_TERM_SCALE * pidProfile->pid[PID_ROLL].I;
    pid.coef[PID_ROLL].Kd = ROLL_D_TERM_SCALE * pidProfile->pid[PID_ROLL].D;
    pid.coef[PID_ROLL].Kf = pidFeedforwardMatch(pidProfile->pid[PID_ROLL].F);
    pid.coef[PID_ROLL].Kb = ROLL_B_TERM_SCALE * pidProfile->pid[PID_ROLL].B;

    // Pitch axis
    pid.coef[PID_PITCH].Kp = PITCH_P_TERM_SCALE * pidProfile->pid[PID_PITCH].P;
    pid.coef[PID_PITCH].Ki = PITCH_I_TERM_SCALE * pidProfile->pid[PID_PITCH].I;
    pid.coef[PID_PITCH].Kd = PITCH_D_TERM_SCALE * pidProfile->pid[PID_PITCH].D;
    pid.coef[PID_PITCH].Kf = pidFeedforwardMatch(pidProfile->pid[PID_PITCH].F);
    pid.coef[PID_PITCH].Kb = PITCH_B_TERM_SCALE * pidProfile->pid[PID_PITCH].B;

    // Yaw axis
    pid.coef[PID_YAW].Kp = YAW_P_TERM_SCALE * pidProfile->pid[PID_YAW].P;
    pid.coef[PID_YAW].Ki = YAW_I_TERM_SCALE * pidProfile->pid[PID_YAW].I;
    pid.coef[PID_YAW].Kd = YAW_D_TERM_SCALE * pidProfile->pid[PID_YAW].D;
    pid.coef[PID_YAW].Kf = pidFeedforwardMatch(pidProfile->pid[PID_YAW].F);
    pid.coef[PID_YAW].Kb = YAW_B_TERM_SCALE * pidProfile->pid[PID_YAW].B;

    // Accumulated error limit
    for (int i = 0; i < XYZ_AXIS_COUNT; i++)
        pid.errorLimit[i] = pidProfile->error_limit[i];

    // Per-axis exponential I-term decay rate
    for (int i = 0; i < PID_AXIS_COUNT; i++)
        pid.itermDecayRate[i] = pidItermDecayRate(pidProfile->iterm_decay_time[i]);

    // Max I-term decay speed in degs/s (linear decay)
    pid.itermDecayLimit = (pidProfile->iterm_decay_limit) ? pidProfile->iterm_decay_limit : 3600;

    // Filters
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        filterUpdate(&pid.gyrorFilter[i], pidProfile->gyro_cutoff[i], pid.freq);
        difFilterUpdate(&pid.dtermFilter[i], pidProfile->dterm_cutoff[i], pid.freq);
        difFilterUpdate(&pid.btermFilter[i], pidProfile->bterm_cutoff[i], pid.freq);
    }

    // Error relax -- always on for roll, pitch and yaw (a fixed-wing always wants bounce-back
    // suppression on every axis, so there is no type or off switch)
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        pt1FilterUpdate(&pid.relaxFilter[i], pidItermRelaxCutoff(pidProfile->iterm_relax[i]), pid.freq);
        pid.itermRelaxLevel[i] = constrain(pidProfile->iterm_relax_level[i], 10, 250);
    }

    // Fixed-wing cross-axis relax: yaw stick activity can soften roll feedback
    // and/or pitch feedback so rudder does not feel like an artificial hold.
    pid.crossAxisRelaxStrength = constrain(pidProfile->cross_axis_relax_strength, 0, 100) * 0.01f;
    pid.crossAxisRelaxPitchStrength = constrain(pidProfile->cross_axis_relax_pitch_strength, 0, 100) * 0.01f;
    pid.crossAxisRelaxLevel = constrain(pidProfile->cross_axis_relax_level, 10, 250);
    const uint8_t crossAxisRelaxCutoff = constrain(pidProfile->cross_axis_relax_cutoff, 1, 100);
    pt1FilterUpdate(&pid.crossAxisRelaxFilter, crossAxisRelaxCutoff, pid.freq);

    // Snap relax (separate per-profile storage, see snapRelaxConfig_t)
    const snapRelaxConfig_t *snapRelaxConfig = snapRelaxConfigs(getCurrentPidProfileIndex());
    pid.snapRelaxStrength = MIN(snapRelaxConfig->strength, 100) * 0.01f;
    pid.snapRelaxThreshold = constrain(snapRelaxConfig->threshold, SNAP_RELAX_THRESHOLD_MIN, 100) * 0.01f;
    pid.snapRelaxWindow = MIN(snapRelaxConfig->window, SNAP_RELAX_TIME_MAX) * 0.001f;
    pid.snapRelaxHold = MIN(snapRelaxConfig->hold, SNAP_RELAX_TIME_MAX) * 0.001f;

    // Prop-hang relax (separate per-profile storage, see propHangConfig_t)
    const propHangConfig_t *propHangConfig = propHangConfigs(getCurrentPidProfileIndex());
    pid.propHangStrength = MIN(propHangConfig->strength, 100) * 0.01f;
    pid.propHangCosAngle = cos_approx(DEGREES_TO_RADIANS(constrain(propHangConfig->angle, PROP_HANG_ANGLE_MIN, PROP_HANG_ANGLE_MAX)));
    pid.propHangFade = MIN(propHangConfig->fade, PROP_HANG_FADE_MAX) * 0.001f;

    // Per-axis stick feel (separate per-profile storage, see pidAxisConfig_t)
    const pidAxisConfig_t *pidAxisConfig = pidAxisConfigs(getCurrentPidProfileIndex());
    for (int i = 0; i < PID_AXIS_COUNT; i++) {
        pid.itermStickLimit[i] = MIN(pidAxisConfig->iterm_stick_limit[i], 100) * 0.01f;
        pid.gyroAuthority[i] = constrain(pidAxisConfig->gyro_authority[i], GYRO_AUTHORITY_MIN, 100) * 0.01f;
        pid.stickRate[i] = MIN(stickRateConfigs(getCurrentPidProfileIndex())->rate[i], DAMPED_STICK_RATE_MAX);
    }


    // Initialise sub-profiles
#ifdef USE_ACC
    levelingInit(pidProfile);
    attHoldInit(pidProfile);
    dampedLockInit(dampedLockConfigs(getCurrentPidProfileIndex()));
#endif
#ifdef USE_ACRO_TRAINER
    acroTrainerInit(pidProfile);
#endif
}

void INIT_CODE pidChangeProfile(const pidProfile_t *pidProfile)
{
    pidLoadProfile(pidProfile);
    //pidResetAxisErrors();
}

void INIT_CODE pidInit(const pidProfile_t *pidProfile)
{
    pidReset();
    speedAttenReset();
    pidSetLooptime(gyro.targetLooptime);
    pidInitFilters(pidProfile);
    pidChangeProfile(pidProfile);

    // Start in the base mode flown now, without a fade: the same targets updateBaseModeWeights()
    // fades towards
    for (int i = 0; i < PID_AXIS_COUNT; i++) {
        pid.rateBlend[i] = pidRateAxis(i) ? 1.0f : 0.0f;
        pid.pWeight[i] = pid.iWeight[i] = pidClosedLoopTarget(i);
    }
    pid.commandedWeight = commandedWeightTarget();
}

void INIT_CODE pidCopyProfile(uint8_t dstPidProfileIndex, uint8_t srcPidProfileIndex)
{
    if (dstPidProfileIndex < PID_PROFILE_COUNT && srcPidProfileIndex < PID_PROFILE_COUNT &&
        dstPidProfileIndex != srcPidProfileIndex) {
        memcpy(pidProfilesMutable(dstPidProfileIndex), pidProfilesMutable(srcPidProfileIndex), sizeof(pidProfile_t));
        memcpy(attitudeLimitsMutable(dstPidProfileIndex), attitudeLimits(srcPidProfileIndex), sizeof(attitudeLimits_t));
        memcpy(fwSpaConfigsMutable(dstPidProfileIndex), fwSpaConfigs(srcPidProfileIndex), sizeof(fwSpaConfig_t));
        memcpy(levelConfigsMutable(dstPidProfileIndex), levelConfigs(srcPidProfileIndex), sizeof(levelConfig_t));
        memcpy(snapRelaxConfigsMutable(dstPidProfileIndex), snapRelaxConfigs(srcPidProfileIndex), sizeof(snapRelaxConfig_t));
        memcpy(propHangConfigsMutable(dstPidProfileIndex), propHangConfigs(srcPidProfileIndex), sizeof(propHangConfig_t));
        memcpy(pidAxisConfigsMutable(dstPidProfileIndex), pidAxisConfigs(srcPidProfileIndex), sizeof(pidAxisConfig_t));
        memcpy(dampedLockConfigsMutable(dstPidProfileIndex), dampedLockConfigs(srcPidProfileIndex), sizeof(dampedLockConfig_t));
        memcpy(stickRateConfigsMutable(dstPidProfileIndex), stickRateConfigs(srcPidProfileIndex), sizeof(stickRateConfig_t));
    }
}


/*
 * 2D Rotation matrix
 *
 *        | cos(r)   -sin(r) |
 *    R = |                  |
 *        | sin(r)    cos(r) |
 *
 *
 *               x³    x⁵    x⁷    x⁹
 * sin(x) = x - ――― + ――― - ――― + ――― - …
 *               3!    5!    7!    9!
 *
 *
 *               x²    x⁴    x⁶    x⁸
 * cos(x) = 1 - ――― + ――― - ――― + ――― - …
 *               2!    4!    6!    8!
 *
 *
 * For very small values of x, sin(x) ~= x and cos(x) ~= 1.
 *
 * In this use case, using two or three terms gives nearly 24bits of
 * resolution, which is what can be stored in a float.
 */

static inline void rotateAxisError(void)
{
      // Not while a snap is relaxed: the airframe yaws 100-200 deg through a pop top, which
      // would carry roll I into pitch and back for no aerodynamic reason.
      const float r = gyro.gyroADCf[Z] * RAD * pid.dT * (1.0f - pid.snapRelax);

      const float t = r * r / 2;
      const float C = t * (1 - t / 6);
      const float S = r * (1 - t / 3);

      const float x = pid.data[PID_ROLL].axisError;
      const float y = pid.data[PID_PITCH].axisError;

      pid.data[PID_ROLL].axisError  -= x * C - y * S;
      pid.data[PID_PITCH].axisError -= y * C + x * S;
}


static float applyItermRelax(int axis, float itermError, float gyroRate, float setpoint)
{
    const float setpointLpf = pt1FilterApply(&pid.relaxFilter[axis], setpoint);
    const float setpointHpf = setpoint - setpointLpf;

    const float itermRelaxFactor = MAX(0, 1.0f - fabsf(setpointHpf) / pid.itermRelaxLevel[axis]);

    itermError *= itermRelaxFactor;

    DEBUG_AXIS(ITERM_RELAX, axis, 0, setpoint * 1000);
    DEBUG_AXIS(ITERM_RELAX, axis, 1, gyroRate * 1000);
    DEBUG_AXIS(ITERM_RELAX, axis, 2, setpointLpf * 1000);
    DEBUG_AXIS(ITERM_RELAX, axis, 3, setpointHpf * 1000);
    DEBUG_AXIS(ITERM_RELAX, axis, 4, itermRelaxFactor * 1000);
    DEBUG_AXIS(ITERM_RELAX, axis, 5, itermError * 1000);

    return itermError;
}

/*
 * I-term stick limit
 *
 * While the pilot holds the stick out, the aircraft flies a commanded rotation. The rate
 * error there comes from F not matching the airspeed or the prop wash, not from a trim the
 * surfaces need. Integrating it winds I up during the roll, and at the stop that I cancels
 * the opposite surface P puts in: the surface only goes back to neutral and the aircraft
 * drifts on (logs: roll I at its limit, up to 190 deg rolled after the stick was centred).
 *
 * From half the limit the accumulation fades out, and beyond the limit it is held. What I
 * already holds (the trim) stays, and decay runs as normal. Not while a leveling mode shapes
 * the axis: there the stick is an angle, and I must trim the held angle.
 */
static float getItermStickFactor(int axis)
{
    const float limit = pid.itermStickLimit[axis];

    if (limit <= 0)
        return 1.0f;

#ifdef USE_ACC
    if (axis != FD_YAW && FLIGHT_MODE(ANGLE_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE | LOITER_MODE | RTH_MODE))
        return 1.0f;
#endif

    const float deflection = fabsf(getRcControlDeflection(axis));
    const float factor = constrainf((limit - deflection) / (0.5f * limit), 0.0f, 1.0f);

    DEBUG_AXIS(ITERM_RELAX, axis, 6, factor * 1000);

    return factor;
}

/*
 * Base mode weights (damper)
 *
 * P = Kp * (w * setpoint - gyro). In the rate loop w is 1 and P acts on the rate error. In DAMPED w
 * is 0: P only damps the rotation, like a traditional RC gyro, and the stick reaches the surface through
 * F alone, which there is exactly the throw (pidAxisKf()), so no gain changes the stick's travel
 * and it is the same as in MANUAL. I is off in DAMPED (iWeight 0): trims, flaps and flap
 * compensation are offsets nothing integrates away.
 *
 * Leveling, the acro trainer while limiting, and an ATT HOLD axis that is holding close their own
 * loop through P and I on their error, so they get full weights (pidClosedLoopTarget()). The stick
 * path and F (rateBlend) follow pidRateAxis() only.
 *
 * Every weight fades over P_WEIGHT_FADE_TIME towards its target, so neither a mode change nor a
 * profile switch steps the surface. When I has faded out, what it held is cleared, so a hold or
 * a leveling mode engaged later starts from zero rather than from a stale trim.
 */
#define P_WEIGHT_FADE_TIME  0.15f   // s, from 0 to 1

static float fadeWeight(float weight, float target)
{
    const float step = pid.dT / P_WEIGHT_FADE_TIME;

    return weight + constrainf(target - weight, -step, step);
}

static void updateBaseModeWeights(int axis)
{
    const float closedLoop = pidClosedLoopTarget(axis);

    pid.rateBlend[axis] = fadeWeight(pid.rateBlend[axis], pidRateAxis(axis) ? 1.0f : 0.0f);
    pid.pWeight[axis] = fadeWeight(pid.pWeight[axis], closedLoop);
    pid.iWeight[axis] = fadeWeight(pid.iWeight[axis], closedLoop);

    DEBUG_AXIS(ITERM_RELAX, axis, 7, pid.pWeight[axis] * 1000);
}

/*
 * Commanded rotation
 *
 * In DAMPED the gyro should not fight a rotation the pilot asks for: in logs P took 26-42 % of the
 * roll throw at small sticks, and the lock pushed against it too. The stick says how fast the
 * aircraft should turn: damped_stick_rate at full stick, shaped like the throw. Rotation in that
 * direction, up to that rate, is commanded; P damps, and the lock opposes, only the rest.
 *
 * This is no rate loop: a steady rotation short of the rate gets nothing added to reach it. Only
 * sustained rotation counts (COMMANDED_RATE_TIME, pid.h), so a wobble while holding stick is still damped
 * both ways. The limit is on the filter's own state: when the stick is let go the commanded rate
 * goes with it, and the damping that stops the rotation is back at once.
 *
 * All in the aircraft's frame, so it holds in reverse flight. While the reverse flight factor
 * fades the aircraft's answer to the stick is uncertain, so the commanded rate fades too.
 *
 * Off in the leveling modes, on yaw too, which has no P weight there to fade it out: they damp
 * yaw in full whatever the setting.
 */
static void updateCommandedRate(int axis, bool gyroActive)
{
    const float gyroRate = gyro.gyroADCf[axis];

    if (pid.stickRate[axis] <= 0 || !gyroActive || !isfinitef(gyroRate)) {
        pid.commandedRate[axis] = 0;
        return;
    }

    const float expected = pid.stickRate[axis] * getThrowSetpoint(axis) / getSetpointFullRate(axis) *
                           reverseFlightGetStickSign(axis) * fabsf(reverseFlightGetAxisFactor(axis)) *
                           pid.commandedWeight;
    const float smoothed = pid.commandedRate[axis] +
                           (gyroRate - pid.commandedRate[axis]) * pid.dT / (COMMANDED_RATE_TIME + pid.dT);

    pid.commandedRate[axis] = constrainf(smoothed, fminf(expected, 0), fmaxf(expected, 0));
}

static void updateCrossAxisRelax(void)
{
    if (pid.crossAxisRelaxStrength <= 0 && pid.crossAxisRelaxPitchStrength <= 0) {
        pid.crossAxisRelaxYawActivity = 0;
        return;
    }

    pid.crossAxisRelaxYawActivity = pt1FilterApply(&pid.crossAxisRelaxFilter, fabsf(getSetpoint(PID_YAW)));
}

static float getCrossAxisRelaxFactor(int axis)
{
    const float strength = (axis == PID_ROLL) ? pid.crossAxisRelaxStrength :
                           (axis == PID_PITCH) ? pid.crossAxisRelaxPitchStrength : 0;

    if (strength <= 0) {
        return 1.0f;
    }

    const float relaxAmount = MIN(1.0f, pid.crossAxisRelaxYawActivity / pid.crossAxisRelaxLevel) * strength;

    return 1.0f - relaxAmount;
}

// One cycle of a linear fade-out over fadeTime, as the fraction left (1..0). Kept as a fraction,
// not as time left, so a profile switch or a settings write during the fade continues it at the
// new rate: time left divided by a shorter new fade time took the relax past its strength, and
// snap relax past 1, which reversed the feedback it relaxes. A fade time of 0 ends it at once.
static float fadeOutStep(float fade, float fadeTime)
{
    return (fadeTime > 0) ? MAX(fade - pid.dT / fadeTime, 0) : 0;
}

/*
 * Snap relax
 *
 * Pop tops, pinwheels and snaps are entered with roll, pitch and yaw slammed in
 * together. The airframe then stalls and autorotates well past the commanded rate
 * (logs show roll at 2-2.5x setpoint), and rate feedback reverses the surfaces
 * against a full stick: up to ~35 % opposite aileron, and the I-term it winds up
 * is left behind as a bump on the exit.
 *
 * A snap is detected when all three sticks pass the threshold within the window of
 * each other, so a slow rolling-harrier style build-up of the same inputs does not
 * count. While the sticks stay past the threshold, and fading out over the hold
 * time after, feedback is relaxed on all three axes only where it opposes the
 * direction the stick was snapped in: P/D pushing back and I winding against it.
 * Feedback that helps the rotation and F are untouched. Yaw mostly lags the stick
 * (logs show ~15 % of the commanded rate), so its feedback helps and is left alone;
 * it is relaxed only when the airframe out-yaws the stick. A heli port would need
 * its own gesture; this one is fixed-wing specific.
 */
static void updateSnapRelax(void)
{
    if (pid.snapRelaxStrength <= 0) {
        pid.snapActive = false;
        pid.snapFade = 0;
        pid.snapRelax = 0;
        return;
    }

    // Cap on the time-above counters, s. Any value well past the window will do.
    const float timeCap = 10.0f;

    bool allAbove = true;
    float first = 0, last = timeCap;

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        if (fabsf(getRcControlDeflection(axis)) >= pid.snapRelaxThreshold) {
            pid.snapAboveTime[axis] = MIN(pid.snapAboveTime[axis] + pid.dT, timeCap);
            first = MAX(first, pid.snapAboveTime[axis]);
            last = MIN(last, pid.snapAboveTime[axis]);
        }
        else {
            pid.snapAboveTime[axis] = 0;
            allAbove = false;
        }
    }

    if (!allAbove) {
        pid.snapActive = false;
    }
    else if (!pid.snapActive && first - last <= pid.snapRelaxWindow) {
        pid.snapActive = true;
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            // In the stick setpoint's sign: setpointUpdate() negates yaw, so yaw's stick sign
            // is flipped. Turned into the aircraft's frame where it is used.
            const float deflection = (axis == FD_YAW) ? -getRcControlDeflection(axis) : getRcControlDeflection(axis);
            pid.snapDirection[axis] = (deflection > 0) ? 1.0f : -1.0f;
        }
    }

    if (pid.snapActive) {
        pid.snapFade = 1;
    }
    else {
        pid.snapFade = fadeOutStep(pid.snapFade, pid.snapRelaxHold);
    }

    pid.snapRelax = pid.snapRelaxStrength * pid.snapFade;

    DEBUG(SNAP_RELAX, 0, lrintf(pid.snapRelax * 1000));
    DEBUG(SNAP_RELAX, 1, pid.snapActive);
    DEBUG(SNAP_RELAX, 2, lrintf((first - last) * 1000));
    DEBUG(SNAP_RELAX, 3, lrintf(getRcControlDeflection(FD_ROLL) * 1000));
    DEBUG(SNAP_RELAX, 4, lrintf(getRcControlDeflection(FD_PITCH) * 1000));
    DEBUG(SNAP_RELAX, 5, lrintf(getRcControlDeflection(FD_YAW) * 1000));
}

// Scale for an error term: below 1 only while a snap is relaxed and the
// error pushes against the snap direction. During the fade-out, a stick reversed
// against the snap gets full feedback back, so the pilot can stop the rotation.
// Error and setpoint are in the aircraft's frame: reverse flight (4D) turns the stick's
// command with its stick sign (pidApplySetpoint()), so the direction is turned the same
// way, at use so it follows a reversal during the snap.
static float getSnapRelaxFactor(int axis, float error, float setpoint)
{
    if (pid.snapRelax <= 0) {
        return 1.0f;
    }

    const float direction = pid.snapDirection[axis] * reverseFlightGetStickSign(axis);

    if (error * direction >= 0 || setpoint * direction < 0) {
        return 1.0f;
    }

    return 1.0f - pid.snapRelax;
}


/*
 * Prop-hang relax
 *
 * In a prop hang the prop torque rolls the airframe, and on a 3D model that torque roll is
 * part of the flying. A rate gyro holding zero roll rate builds roll I until the ailerons
 * cancel the torque (logs show the roll rate held at ~0 deg/s with the gyro on, against a
 * natural 30-135 deg/s torque roll with it off).
 *
 * A hang is the nose within the configured angle of vertical, the vertical speed within
 * PROP_HANG_VARIO_MAX (an up-line has the nose just as vertical but climbs at 3-30 m/s), for
 * PROP_HANG_ENTRY_TIME, in DAMPED. It needs an altitude estimate: without one an
 * up-line cannot be told from a hang, so nothing is relaxed. While hanging, roll I stops
 * building and what it holds bleeds off, so the prop is free to roll the airframe; P, D and F
 * are untouched, so the stick still rolls it and P still damps a gust. Roll only: in a hang
 * the rudder and elevator steer the nose. With reverse thrust (4D) the hang is tail up and
 * counts the same. Once the hang ends, the relax fades out over the
 * fade time.
 *
 * The vertical speed is smoothed over about a second first. In hangs with the slipstream over
 * the airframe (4D test logs) the baro vario swung +-2-3 m/s from one moment to the next, which
 * hid two thirds of the hang; an up-line climbs steadily.
 *
 * Yaw: torque rolling fast about an axis a few degrees off the body X axis (coning), the
 * yaw gyro sees a steady share of the roll rate, about 0.1x in the hang logs. That
 * is no yaw error the rudder could remove, and yaw I wound up against it until the rudder
 * sat on its stop for seconds. While hanging and rolling faster than
 * PROP_HANG_YAW_ROLL_RATE, yaw I stops building. Nothing is bled off: the yaw trim it
 * already holds stays, and it builds again as soon as the roll slows.
 *
 * DAMPED has no I, so while hanging this only lets go of the DAMPED lock on roll. The I parts act
 * when a mode with I (leveling, ATT HOLD) takes over out of a hang, while the relax fades out.
 */
#define PROP_HANG_VARIO_MAX     2.0f    // m/s
#define PROP_HANG_ENTRY_TIME    0.5f    // s
#define PROP_HANG_BLEED_TIME    0.5f    // s, time constant of the roll I bleed while hanging
#define PROP_HANG_YAW_ROLL_RATE 200.0f  // deg/s

static void resetPropHangRelax(void)
{
    pid.propHangTime = 0;
    pid.propHangFadeLeft = 0;
    pid.propHangRelax = 0;
    pid.propHangYawRelax = 0;
}

static void updatePropHangRelax(void)
{
    if (pid.propHangStrength <= 0) {
        resetPropHangRelax();
        return;
    }

    // Leveling and hold layers need roll I to hold their target, so only in DAMPED
    const bool dampedFlight = !FLIGHT_MODE(ANGLE_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE |
                                           LOITER_MODE | RTH_MODE | ATTHOLD_MODE | TRAINER_MODE);

    // rMat[2][0] is the nose-up component of the body X axis: 1 pointing straight up.
    // Reverse flight (4D): with the thrust reversed the aircraft hangs tail up, nose down.
    const float noseUp = rMat[2][0];
    const float hangUp = (reverseFlightGetDirection() < 0) ? -noseUp : noseUp;
    const float vario = hasEstimatedAltitude() ? pt1FilterApply(&pid.propHangVarioFilter, getVario()) : 0;

    const bool hanging = dampedFlight && hasEstimatedAltitude() &&
                         hangUp >= pid.propHangCosAngle &&
                         fabsf(vario) <= PROP_HANG_VARIO_MAX;

    pid.propHangTime = hanging ? MIN(pid.propHangTime + pid.dT, PROP_HANG_ENTRY_TIME) : 0;

    if (pid.propHangTime >= PROP_HANG_ENTRY_TIME) {
        pid.propHangFadeLeft = 1;
    }
    else {
        pid.propHangFadeLeft = fadeOutStep(pid.propHangFadeLeft, pid.propHangFade);
    }

    pid.propHangRelax = pid.propHangStrength * pid.propHangFadeLeft;
    pid.propHangYawRelax = (fabsf(gyro.gyroADCf[FD_ROLL]) > PROP_HANG_YAW_ROLL_RATE) ? pid.propHangRelax : 0;

    DEBUG(PROP_HANG, 0, lrintf(pid.propHangRelax * 1000));
    DEBUG(PROP_HANG, 1, lrintf(noseUp * 1000));
    DEBUG(PROP_HANG, 2, lrintf(vario * 100));
    DEBUG(PROP_HANG, 3, lrintf(pid.propHangTime * 1000));
    DEBUG(PROP_HANG, 4, hasEstimatedAltitude());
    DEBUG(PROP_HANG, 5, dampedFlight);
    DEBUG(PROP_HANG, 6, lrintf(pid.propHangYawRelax * 1000));
}

static float pidApplySetpoint(uint8_t axis)
{
    // Base mode weights and stick path for this loop
    updateBaseModeWeights(axis);

    // Stick setpoint: the rate command in the rate loop, the throw in DAMPED (as a rate-like
    // setpoint, see getThrowSetpoint()), faded between the two
    const float blend = pid.rateBlend[axis];
    const float stick = getSetpoint(axis) * blend + getThrowSetpoint(axis) * (1.0f - blend);

    // Reverse flight (4D): the stick moves the surfaces the same way in both directions,
    // so where they work the other way round it asks the aircraft to turn the other way.
    // Turn the command into the aircraft's frame here, so the leveling layers and the
    // gyro all work in that frame. With reverse_*_stick ON the stick already commands the
    // aircraft's rotation and stays as it is. Exactly 1 with normal throttle.
    float setpoint = stick * reverseFlightGetStickSign(axis);

    // The stick's share of the setpoint, for the stick feed and the TV loop. ANGLE and the
    // modes leveling with it take the stick as an angle and replace the rate command.
    float stickSetpoint = stick;

#ifdef USE_ACC
    // Apply leveling modes
    if (FLIGHT_MODE(ANGLE_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE | LOITER_MODE | RTH_MODE)) {
        // Failsafe/GPS rescue/GPS nav take priority over ATT HOLD and force recovery to level,
        // even while holding an off-level attitude -- a deliberate safety choice.
        setpoint = angleModeApply(axis, setpoint);
        if (axis != FD_YAW)
            stickSetpoint = 0;
    }
    else {
        // Next engagement starts the level target from the attitude at that moment
        angleModeReset();

        if (FLIGHT_MODE(ATTHOLD_MODE)) {
            setpoint = attHoldApply(axis, setpoint);
        }
#ifdef USE_ACRO_TRAINER
        else if (FLIGHT_MODE(TRAINER_MODE)) {
            setpoint = acroTrainerApply(axis, setpoint);
        }
#endif
    }
#endif

    // Save setpoint
    pid.data[axis].setPoint = setpoint;
    pid.data[axis].stickSetPoint = stickSetpoint;
    pid.data[axis].stickFeedSetPoint = stick;

    return setpoint;
}

static float pidApplyGyroRate(uint8_t axis)
{
    // Get gyro rate
    float gyroRate = gyro.gyroADCf[axis];

    // Bandwidth limiter
    gyroRate = filterApply(&pid.gyrorFilter[axis], gyroRate);

    // Save current rate
    pid.data[axis].gyroRate = gyroRate;

    return gyroRate;
}

/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** MODE 0 - PASSTHROUGH
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

static void pidApplyMode0(uint8_t axis)
{
    // Rate setpoint
    float setpoint = pidApplySetpoint(axis);

  //// Unused term
    pid.data[axis].P = 0;
    pid.data[axis].I = 0;
    pid.data[axis].D = 0;

  //// F-term

    // Calculate feedforward component
    pid.data[axis].F = pidAxisKf(axis) * setpoint;

  //// PID Sum

    // Calculate PID sum. Reverse flight: correction reversed and faded, stick unchanged
    // (see reverseFlightStickFeed()). Factor 1 and no stick feed with normal throttle.
    const float factor = reverseFlightGetAxisFactor(axis);
    pid.data[axis].pidSum = pid.data[axis].F * factor +
                            reverseFlightStickFeed(axis, factor, pidAxisKf(axis)) +
                            getTrimSurfaceOffset(axis) * reverseFlightGetManualSign(axis);
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** MODE 1 - FIXED-WING RATE PID
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

// Linear interpolation through a curve's (ascending-x) points, evaluated on
// a 0..1 magnitude -- |stick deflection| for per-axis gain curves, throttle
// for fw_tpa_curve. Mirrors mixerEvaluateCurve()'s algorithm but the domain
// is unipolar since the caller always passes a magnitude.
static float pidEvaluateGainCurve(const gainCurve_t *curve, float mag)
{
    const int n = curve->count;

    if (n < 2)
        return 1.0f;

    const float xs = mag * 1000.0f;

    if (xs <= curve->points[0].x)
        return curve->points[0].y * 0.01f;

    if (xs >= curve->points[n - 1].x)
        return curve->points[n - 1].y * 0.01f;

    for (int i = 0; i < n - 1; i++) {
        const gainCurvePoint_t *p0 = &curve->points[i];
        const gainCurvePoint_t *p1 = &curve->points[i + 1];

        if (xs >= p0->x && xs <= p1->x) {
            const float t = (p1->x != p0->x) ? (xs - p0->x) / (float)(p1->x - p0->x) : 0;
            return (p0->y + t * (p1->y - p0->y)) * 0.01f;
        }
    }

    return 1.0f;
}

// Gain curve position (0..1) for an axis: its |stick deflection|. Shared with
// the thrust-vector loop so its runtime gains report the same position.
float pidGetGainCurvePosition(uint8_t axis)
{
    return fminf(1.0f, fabsf(getRcControlDeflection(axis)));
}

// Scale from a gain curve (1..GAIN_CURVE_COUNT, 0 = none) at this axis's
// |stick deflection|. Shared with the thrust-vector loop's tv_gain_curve, so
// both loops read the same curve pool the same way. Out-of-range indices (MSP
// and CLI array writes are unchecked) count as no curve.
float pidGetGainCurveScale(uint8_t curveIndex, uint8_t axis)
{
    return pidGetGainCurveScaleAt(curveIndex, pidGetGainCurvePosition(axis));
}

// Same, at a caller-supplied 0..1 position (GPS speed attenuation's speed / speed_max).
float pidGetGainCurveScaleAt(uint8_t curveIndex, float position)
{
    return (curveIndex > 0 && curveIndex <= GAIN_CURVE_COUNT)
        ? pidEvaluateGainCurve(gainCurves(curveIndex - 1), position)
        : 1.0f;
}

static float pidAxisGainCurve(uint8_t axis)
{
    return pidGetGainCurveScale(pid.gainCurveIndex[axis], axis);
}

static float pidThrottleAttenuation(void)
{
    // Throttle is a proxy for prop-wash dynamic pressure over the control
    // surfaces, not airspeed -- on aircraft that hover/harrier at or past
    // stall, surfaces stay authoritative at high throttle regardless of
    // airspeed, so gain is attenuated as throttle rises, not as it falls.
    // Mirrors masterGain + gain_curve: fwTpaGain is the baseline scale, an
    // optional curve from the same shared pool further shapes it by
    // throttle (0..1) instead of |stick deflection|. Applied (with GPS speed) to P, D,
    // F and B through pidSurfaceAttenuation(); not to I or MANUAL.
    return pid.fwTpaGain * pidGetGainCurveScaleAt(pid.fwTpaCurveIndex, getThrottle());
}

// Throttle and GPS speed attenuation together, as applied to the surface terms.
// Floored so a curve point near zero, or both baselines at their minimum, can
// never leave the surfaces without throw: F carries most of the stick authority,
// so a zero here would leave the sticks almost nothing to move.
static float pidSurfaceAttenuation(void)
{
#ifdef USE_ACC
    // A setup wizard's gyro check, at zero throttle and no airspeed: don't let a curve
    // that is low at idle shrink the response the pilot is looking for.
    if (levelingBenchCheck()) {
        return 1.0f;
    }
#endif

    return fmaxf(pidThrottleAttenuation() * speedAttenGetScale(), PID_ATTENUATION_MIN);
}

static uint32_t pidScaleToCentiPercent(float scale)
{
    return lrintf(fmaxf(0.0f, scale) * 10000.0f);
}

static uint32_t pidGainToCenti(float gain)
{
    return lrintf(fmaxf(0.0f, gain) * 100.0f);
}

void pidGetRuntimeGains(pidRuntimeGains_t *runtimeGains)
{
    memset(runtimeGains, 0, sizeof(*runtimeGains));

    const float fwTpa = pidThrottleAttenuation();
    const float fwSpa = speedAttenGetScale();
    const float atten = pidSurfaceAttenuation();
    runtimeGains->fwTpa = pidScaleToCentiPercent(fwTpa);
    runtimeGains->fwSpa = pidScaleToCentiPercent(fwSpa);
    runtimeGains->fwSpaSpeed = lrintf(speedAttenGetSpeed() * 10.0f);
    runtimeGains->fwSpaEnabled = speedAttenIsEnabled();

    for (int axis = 0; axis < PID_AXIS_COUNT; axis++) {
        const pidf_t *raw = &currentPidProfile->pid[axis];
        const float gainCurve = pidAxisGainCurve(axis);
        const float masterGain = pid.masterGain[axis] * gainCurve;

        runtimeGains->raw[axis] = *raw;
        runtimeGains->masterGain[axis] = currentPidProfile->master_gain[axis];
        runtimeGains->gainCurve[axis] = pidScaleToCentiPercent(gainCurve);
        runtimeGains->gainCurvePosition[axis] = pidScaleToCentiPercent(pidGetGainCurvePosition(axis));

        runtimeGains->effective[axis].P = pidGainToCenti(raw->P * masterGain * atten);
        runtimeGains->effective[axis].I = pidGainToCenti(raw->I * masterGain);
        runtimeGains->effective[axis].D = pidGainToCenti(raw->D * masterGain * atten);
        runtimeGains->effective[axis].F = pidGainToCenti(raw->F * atten);
        runtimeGains->effective[axis].B = pidGainToCenti(raw->B * atten);
    }
}

/*
 * Reverse flight (4D): a trim per direction
 *
 * The motor torque reverses with the prop, so I is not carried across a reversal. Starting
 * each leg from zero would let the torque roll the aircraft until roll I had built up again.
 * The torque is the same every time, so each direction keeps a slow average of the I it
 * settled at, and a reversal starts the new leg from the one learned for it.
 *
 * The average only follows I while it is building normally: not while held (handover, motor
 * stopped, saturated, on the ground, PASSTHROUGH/MANUAL, DAMPED), so a transient that the hold or the
 * saturation already caught does not end up in the trim, and with REVERSE_TRIM_TIME a short
 * spike (a yaw drop-out at the end of a hang) only moves it a little. Every flight starts
 * from zero: the trims are cleared until the aircraft is airborne.
 */
#define REVERSE_TRIM_TIME       1.0f    // s, time constant of the per-direction I average

static inline int reverseTrimIndex(void)
{
    return (reverseFlightGetDirection() < 0) ? 1 : 0;
}

static void pidUpdateReverseTrim(uint8_t axis, bool held)
{
    const reverseFlightState_e state = reverseFlightGetState();

    if (state == REVERSE_STATE_OFF || state == REVERSE_STATE_DISARMED || state == REVERSE_STATE_GROUND) {
        pid.reverseTrim[axis][0] = 0;
        pid.reverseTrim[axis][1] = 0;
        return;
    }

    if (held || (state != REVERSE_STATE_FORWARD && state != REVERSE_STATE_REVERSE))
        return;

    float *trim = &pid.reverseTrim[axis][reverseTrimIndex()];
    *trim += (pid.data[axis].axisError - *trim) * (pid.dT / (REVERSE_TRIM_TIME + pid.dT));
}

static void pidApplyMode1(uint8_t axis)
{
    // Rate setpoint
    const float setpoint = pidApplySetpoint(axis);

    // Get gyro rate
    const float gyroRate = pidApplyGyroRate(axis);

    // Calculate error rate
    const float errorRate = setpoint - gyroRate;

    // Throttle- and GPS speed-based gain attenuation
    const float atten = pidSurfaceAttenuation();

    // Cross-axis relax
    const float crossAxisRelax = getCrossAxisRelaxFactor(axis);

    // P's error: the setpoint weighted (see updateBaseModeWeights()), 1 = the rate error. At 0 it
    // is the rotation the stick doesn't explain (see updateCommandedRate())
    const float pWeight = pid.pWeight[axis];
    const float pErrorRate = pWeight * setpoint + (1.0f - pWeight) * pid.commandedRate[axis] - gyroRate;

    // Snap relax: feedback pushing against a snapped stick
    const float snapRelax = getSnapRelaxFactor(axis, errorRate, setpoint);
    const float snapRelaxP = getSnapRelaxFactor(axis, pErrorRate, setpoint);

    // Optional per-axis curve scaling master gain by |stick deflection|
    const float curveMult = pidAxisGainCurve(axis);
    const float masterGain = pid.masterGain[axis] * curveMult;


  //// P-term

    // Calculate P-component
    pid.data[axis].P = pid.coef[axis].Kp * masterGain * atten * crossAxisRelax * snapRelaxP * pErrorRate;


  //// D-term (gyro only)

    // Calculate D-term with bandwidth limit
    const float dTerm = difFilterApply(&pid.dtermFilter[axis], -gyroRate);

    // Calculate D-component. Relaxed only while it pushes against the snap too.
    const float snapRelaxD = getSnapRelaxFactor(axis, dTerm, setpoint);
    pid.data[axis].D = pid.coef[axis].Kd * masterGain * atten * crossAxisRelax * snapRelaxD * dTerm;

    // Gyro authority: at weight 0, P and D together get at most this much travel, so the gyro
    // evens out gusts and stops the rotation but never takes the stick's travel. Lifted with
    // the weight: at 1 P also carries the stick, and leveling and ATT HOLD need full authority.
    const float authority = pid.gyroAuthority[axis] + (1.0f - pid.gyroAuthority[axis]) * pWeight;
    const float feedback = fabsf(pid.data[axis].P + pid.data[axis].D);
    if (feedback > authority) {
        const float scale = authority / feedback;
        pid.data[axis].P *= scale;
        pid.data[axis].D *= scale;
    }


  //// I-term

    // Apply error relax. Cross-axis relax slows the accumulation here and is NOT
    // applied again to the I output below: scaling the output as well made I drop
    // immediately when rudder was applied and jump back on release (#112).
    // Prop-hang relax holds roll I back so the prop torque can roll the airframe, and yaw I
    // while it torque rolls fast (see updatePropHangRelax)
    const float propHangRelax = (axis == PID_ROLL) ? pid.propHangRelax :
                                (axis == PID_YAW) ? pid.propHangYawRelax : 0;

    const float itermErrorRate = applyItermRelax(axis, errorRate, gyroRate, setpoint) * crossAxisRelax * snapRelax *
                                 (1.0f - propHangRelax) * getItermStickFactor(axis);

    // Saturation
    const bool saturation = (pidAxisSaturated(axis) && pid.data[axis].axisError * itermErrorRate > 0);

    // While PASSTHROUGH or MANUAL drives the surfaces the gyro is not tracking this setpoint, so
    // integrating the error only winds I up, and it was released as a bump on switching back
    // (with a leveling mode also on, decay is suspended and nothing bled it off). Hold the
    // accumulation; decay below still applies as normal.
    const bool bypassed = mixerStabilizationBypassed();

    // Before takeoff (isAirborne(), latched until disarm) the aircraft is on the ground and
    // cannot follow the setpoint: a tail-dragger sitting nose-up in ANGLE asks for nose-down
    // that never comes. Arming is often half a minute before takeoff, and with leveling
    // suspending decay, I reached error_limit and the aircraft took off with the elevator
    // wound in. Hold the accumulation until airborne; decay below runs at the normal rate.
    const bool onGround = !isAirborne();

    // DAMPED: no I (see updateBaseModeWeights()). Only builds while it is fully on, i.e. in
    // leveling, an ATT HOLD axis holding or the trainer limiting.
    const bool dampedNoI = (pid.iWeight[axis] < 1.0f);

    // Reverse flight (4D): while the surfaces have little or no authority (stopping, or
    // gliding slowly with the motor stopped) the error says nothing about the trim the
    // surfaces need, so hold the accumulation. The factor is 1 with normal throttle.
    // The same holds on every axis while the thrust has reversed but the aircraft still moves
    // the old way, including a coupled axis whose gimbal gyro is already back on: the error
    // there is mostly the rotation left over from the old direction, which would wind I to its
    // limit and leave the surface deflected after it stopped. P, D and F still stop it.
    const bool reverseHold = fabsf(reverseFlightGetAxisFactor(axis)) < REVERSE_FLIGHT_ITERM_HOLD ||
                             reverseFlightGetState() == REVERSE_STATE_HANDOVER;

    // When the motor reverses, so does its torque, and the aircraft flies the other way:
    // the I that trimmed out the old direction would push the wrong way. Start from the trim
    // last learned in the new direction instead (see pidUpdateReverseTrim()), 0 the first time.
    if (reverseFlightJustReversed()) {
        pid.data[axis].axisError = pid.reverseTrim[axis][reverseTrimIndex()];
    }

    // I-term change
    const bool itermHeld = saturation || bypassed || onGround || dampedNoI || reverseHold;
    const float itermDelta = itermHeld ? 0 : itermErrorRate * pid.dT;

    // Calculate I-component
    pid.data[axis].axisError = limitf(pid.data[axis].axisError + itermDelta, pid.errorLimit[axis]);

    // Bleed off the roll I that was holding the airframe against the torque before the hang
    if (axis == PID_ROLL && propHangRelax > 0) {
        pid.data[axis].axisError -= pid.data[axis].axisError * MIN(propHangRelax * pid.dT / PROP_HANG_BLEED_TIME, 1.0f);
    }
    pidUpdateReverseTrim(axis, itermHeld);

    // Faded out in DAMPED, and what it held cleared once it is out (see updateBaseModeWeights())
    if (pid.iWeight[axis] <= 0) {
        pid.data[axis].axisError = 0;
    }
    pid.data[axis].I = pid.coef[axis].Ki * masterGain * pid.data[axis].axisError * pid.iWeight[axis];

    // Apply error decay (fixed rate -- no ground/airborne distinction; a plane
    // sitting on its wheels isn't at risk of tipping over from I-term windup
    // the way a loaded heli rotor disk is, so there's no need to decay faster
    // while landed) -- but suspended while a leveling/attitude-hold layer is
    // actively shaping this axis's setpoint. Those layers (ANGLE/GPS rescue/
    // failsafe/loiter/RTH's shared angleModeApply on roll+pitch, the
    // acro trainer only while limiting, and ATTHOLD on an axis that is actually
    // holding a target) fundamentally need a sustained I-term to hold a
    // corrected attitude against a persistent disturbance once the rate error
    // itself has settled to ~0 -- an unconditional decay quietly erodes exactly
    // that contribution, which feels indistinguishable from the correction just
    // giving up after a couple of seconds even though the true attitude error
    // never went away. DAMPED/MANUAL flight still decay
    // normally -- and so does an ATTHOLD axis that's free-tracking
    // (stick active, or still settling after release): there it's plain rate
    // flight, so it should bleed I exactly like normal mode rather than carry
    // stale I from an earlier maneuver into the next hold.
    //
    // An ATTHOLD axis that IS holding is the one exception to "suspended":
    // it decays at a small fraction of the normal rate instead of not at all.
    // With no bleed whatsoever, I left over from before the hold engaged (or
    // from a disturbance long gone) would keep the surfaces parked off-center
    // forever even with zero attitude error and zero motion -- e.g. sitting on
    // the bench, where nothing the hold does can ever move the aircraft. A
    // slow bleed still lets the hold carry a real steady disturbance (torque
    // roll): the outer attitude loop just re-grows whatever I is needed, at the
    // cost of a small sag -- while anything not actually needed drains away.
    const flightModeFlags_e rollPitchLevelingModes = ANGLE_MODE | GPS_RESCUE_MODE
        | FAILSAFE_MODE | LOITER_MODE | RTH_MODE;

    bool trainerLimitingThisAxis = false;
#ifdef USE_ACRO_TRAINER
    trainerLimitingThisAxis = FLIGHT_MODE(TRAINER_MODE) && acroTrainerIsLimiting(axis);
#endif

    float attHoldDecayScale = 1.0f;
#ifdef USE_ACC
    attHoldDecayScale = attHoldIDecayScale(axis);
#endif

    const bool isYaw = (axis == FD_YAW);
    const bool levelingModeShapingThisAxis = trainerLimitingThisAxis
        || (!isYaw && FLIGHT_MODE(rollPitchLevelingModes));

    // On the ground I is not accumulating, so decay at the normal rate whatever the mode.
    if (onGround) {
        attHoldDecayScale = 1.0f;
    }

    if (!levelingModeShapingThisAxis || onGround) {
        const float errorDecay = limitf(pid.data[axis].axisError * pid.itermDecayRate[axis] * attHoldDecayScale, pid.itermDecayLimit * attHoldDecayScale);

        pid.data[axis].axisError -= errorDecay * pid.dT;
    }


  //// Feedforward

    // Calculate F component. Attenuated like P and D: a surface made more effective by
    // prop wash or airspeed needs less deflection for the same rate, and F sets that
    // deflection far more than the small P-term does.
    pid.data[axis].F = pidAxisKf(axis) * atten * setpoint;


  //// Feedforward Boost (FF Derivative)

    // B is the rate loop's: it boosts the rate command's feedforward, so it differentiates the
    // setpoint as that loop sees it (the throw path swapped back for the rate path, which leaves
    // leveling and hold shaping in) and fades with rateBlend. Off in DAMPED, where the stick reaches the surface
    // through the throw alone; not differentiating the blend itself, so a mode change adds no kick.
    const float blend = pid.rateBlend[axis];
    const float rateSetpoint = setpoint + (1.0f - blend) * (getSetpoint(axis) - getThrowSetpoint(axis)) *
                                          reverseFlightGetStickSign(axis);

    // Calculate B-term with bandwidth limit
    const float bTerm = difFilterApply(&pid.btermFilter[axis], rateSetpoint);

    // Calculate B-component
    pid.data[axis].B = pid.coef[axis].Kb * atten * blend * bTerm;


  //// PID Sum

    // Calculate sum of all terms (no Offset/HSI term -- heli-only). The captured radio trim is
    // a surface offset, not a rate command: it is added here outside the gains so the surface
    // stays trimmed while the control law reads a centred stick.
    const float trimSurface = atten * getTrimSurfaceOffset(axis);

    // The lock is a surface command outside master gain, with the same speed/throttle attenuation.
    float lockSurface = 0;
#ifdef USE_ACC
    lockSurface = atten * dampedLockApply(axis);
#endif

    pid.data[axis].pidSum = pid.data[axis].P + pid.data[axis].I + pid.data[axis].D +
                            pid.data[axis].F + pid.data[axis].B + lockSurface;

    // Reverse flight (4D): the surfaces work the other way round once the aircraft flies
    // backwards, and the gyro has no say while it stops (flight/reverse_flight.c). Applied
    // to the sum, so the terms (and I in particular) stay in the aircraft's frame: a
    // rotation demand, not a surface position. The stick part of the setpoint was turned
    // with the same sign, so it cancels: the stick moves the surface as forward, and only
    // the gyro's correction reverses. The stick feed keeps the stick at full throw while
    // the factor fades. Each axis gets the factor of its reverse_*_gyro mode, and with
    // reverse_*_stick ON the stick reverses with it. Factor 1 and no stick feed with
    // normal throttle.
    // The lock is a gyro correction in the aircraft's frame like P, so it is in the sum: it
    // reverses and fades with the factor.
    // The trim surface is stick, not gyro: it stays at any factor and turns only with the stick.
    const float factor = reverseFlightGetAxisFactor(axis);
    pid.data[axis].pidSum = pid.data[axis].pidSum * factor +
                            reverseFlightStickFeed(axis, factor, pidAxisKf(axis) * atten) +
                            trimSurface * reverseFlightGetManualSign(axis);
}


void pidController(const pidProfile_t *pidProfile, timeUs_t currentTimeUs)
{
    UNUSED(pidProfile);
    UNUSED(currentTimeUs);

    // Rotate pitch/roll axis error with yaw rotation
    rotateAxisError();

    updateCrossAxisRelax();

    updateSnapRelax();

    updatePropHangRelax();

    speedAttenUpdate(pid.dT);

    DEBUG(GAIN_ATTEN, 0, lrintf(pidThrottleAttenuation() * 1000));
    DEBUG(GAIN_ATTEN, 1, lrintf(speedAttenGetScale() * 1000));
    DEBUG(GAIN_ATTEN, 2, lrintf(speedAttenGetSpeed() * 10));
#ifdef USE_GPS
    DEBUG(GAIN_ATTEN, 3, MAX(gpsSol.speed3d, gpsSol.groundSpeed));
    DEBUG(GAIN_ATTEN, 4, STATE(GPS_FIX) ? 1 : 0);
#endif

    const bool gyroActive = pid.pidMode != 0 && !gyroOverflowDetected();
    pid.commandedWeight = fadeWeight(pid.commandedWeight, commandedWeightTarget());
    for (int axis = 0; axis < PID_AXIS_COUNT; axis++) {
        updateCommandedRate(axis, gyroActive);
    }

#ifdef USE_ACC
    // All axes use this cycle's mode and prop-hang release. Even an uncommanded
    // yaw axis in a bank can oppose a leveling or navigation controller.
    const bool damped = !FLIGHT_MODE(ANGLE_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE | LOITER_MODE |
                                      RTH_MODE | ATTHOLD_MODE | TRAINER_MODE);
    dampedLockUpdate(gyroActive ? gyro.gyroADCf : NULL, pid.commandedRate, damped, pid.propHangRelax);
#endif

    // Apply PID for each axis. Only mode 0 (feedforward only, no gyro) and mode 1
    // exist; pid_mode accepts 0..9, so any other value runs the stabilized mode 1
    // rather than silently dropping all gyro correction.
    switch (pid.pidMode) {
        case 0:
            pidApplyMode0(PID_ROLL);
            pidApplyMode0(PID_PITCH);
            pidApplyMode0(PID_YAW);
            break;
        default:
            pidApplyMode1(PID_ROLL);
            pidApplyMode1(PID_PITCH);
            pidApplyMode1(PID_YAW);
            break;
    }

    // Reset PID control if gyro overflow detected
    if (gyroOverflowDetected())
        pidReset();
}
