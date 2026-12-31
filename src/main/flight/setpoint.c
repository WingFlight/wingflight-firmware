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
#include <math.h>

#include "platform.h"

#include "build/debug.h"

#include "common/axis.h"
#include "common/maths.h"

#include "config/config.h"
#include "config/feature.h"

#include "flight/pid.h"
#include "flight/tv_pid.h"
#include "flight/imu.h"
#include "flight/position.h"
#include "flight/airborne.h"

#include "fc/runtime_config.h"
#include "fc/rc.h"
#include "fc/rc_rates.h"

#include "setpoint.h"


#define SP_SMOOTHING_FILTER_MIN_HZ            10
#define SP_SMOOTHING_FILTER_MAX_HZ          1000

#define SP_MAX_UP_CUTOFF                   20.0f
#define SP_MAX_DN_CUTOFF                    0.5f

#define SP_BOOST_SCALE                   0.1e-4f

#define DYNAMIC_DEADBAND_SCALE             5e-4f
#define DYNAMIC_DEADBAND_LIMIT             0.40f
#define DYNAMIC_CEILING_LIMIT              0.40f

// Least full-stick rate the throw path scales to, deg/s (see getSetpointFullRate())
#define SETPOINT_FULL_RATE_MIN             10.0f


typedef struct
{
    float setpoint[3];
    float throwSetpoint[3];
    float deflection[3];
    float trimDeflection[3];

    const throwConfig_t *throwConfig;

    float limited[3];
    float responseAccel[3];
    float responseFactor[3];

    float smoothingFactor;
    uint16_t smoothingCutoff;
    filter_t smoothingFilter[3];

    float boostGain[3];
    difFilter_t boostFilter[3];

    float yawDynamicCeiling;
    float yawDynamicCeilingGain;
    float yawDynamicDeadband;
    float yawDynamicDeadbandGain;

    pt1Filter_t yawDynamicSepointLPF;
    difFilter_t yawDynamicSepointDiff;

} setpointData_t;

static FAST_DATA_ZERO_INIT setpointData_t sp;


//// Adjustment Functions

int get_ADJUSTMENT_PITCH_SP_BOOST_GAIN(void)
{
    return currentControlRateProfile->setpoint_boost_gain[FD_PITCH];
}

void set_ADJUSTMENT_PITCH_SP_BOOST_GAIN(int value)
{
    currentControlRateProfile->setpoint_boost_gain[FD_PITCH] = value;
}

int get_ADJUSTMENT_ROLL_SP_BOOST_GAIN(void)
{
    return currentControlRateProfile->setpoint_boost_gain[FD_ROLL];
}

void set_ADJUSTMENT_ROLL_SP_BOOST_GAIN(int value)
{
    currentControlRateProfile->setpoint_boost_gain[FD_ROLL] = value;
}

int get_ADJUSTMENT_YAW_SP_BOOST_GAIN(void)
{
    return currentControlRateProfile->setpoint_boost_gain[FD_YAW];
}

void set_ADJUSTMENT_YAW_SP_BOOST_GAIN(int value)
{
    currentControlRateProfile->setpoint_boost_gain[FD_YAW] = value;
}

int get_ADJUSTMENT_YAW_DYN_CEILING_GAIN(void)
{
    return currentControlRateProfile->yaw_dynamic_ceiling_gain;
}

void set_ADJUSTMENT_YAW_DYN_CEILING_GAIN(int value)
{
    currentControlRateProfile->yaw_dynamic_ceiling_gain = value;
    sp.yawDynamicCeilingGain = value * DYNAMIC_DEADBAND_SCALE;
}

int get_ADJUSTMENT_YAW_DYN_DEADBAND_GAIN(void)
{
    return currentControlRateProfile->yaw_dynamic_deadband_gain;
}

void set_ADJUSTMENT_YAW_DYN_DEADBAND_GAIN(int value)
{
    currentControlRateProfile->yaw_dynamic_deadband_gain = value;
    sp.yawDynamicDeadbandGain = value * DYNAMIC_DEADBAND_SCALE;
}

int get_ADJUSTMENT_YAW_DYN_DEADBAND_FILTER(void)
{
    return currentControlRateProfile->yaw_dynamic_deadband_filter;
}

void set_ADJUSTMENT_YAW_DYN_DEADBAND_FILTER(int value)
{
    currentControlRateProfile->yaw_dynamic_deadband_filter = value;
    pt1FilterUpdate(&sp.yawDynamicSepointLPF, value / 10.0f, pidGetPidFrequency());
}


//// Access Functions

float getSetpoint(int axis)
{
    return sp.setpoint[axis];
}

float getDeflection(int axis)
{
    return sp.deflection[axis];
}

// Full-stick rate of the rates curve, deg/s. Floored so the throw path keeps a scale with
// rc_rate at 0.
float getSetpointFullRate(int axis)
{
    return fmaxf(applyRatesCurve(axis, 1.0f), SETPOINT_FULL_RATE_MIN);
}

// Full-stick throw of the stick path, 0..1 of the PASSTHROUGH throw
float getStickThrow(int axis)
{
    return constrain(sp.throwConfig->stick_throw[axis], STICK_THROW_MIN, STICK_THROW_MAX) * 0.01f;
}

// Stick shape of the throw path, -1..1: cubic expo, the same axis expo as the rates curve
static float applyThrowExpo(int axis, float stick)
{
    const float expo = MIN(currentControlRateProfile->rcExpo[axis], CONTROL_RATE_CONFIG_RC_EXPO_MAX) * 0.01f;
    const float x = fminf(fabsf(stick), 1.0f);

    return copysignf(x * (1.0f - expo) + x * x * x * expo, stick);
}

// The stick in DAMPED: the throw shape scaled to the full-stick rate, so it is a rate-like
// setpoint that ATT HOLD, the acro trainer and B can take as they take the rate setpoint, and
// the F-term turns it back into the throw with Kf = throw / full rate (see pidApplyMode1()).
// No gain, F or rate changes the surface travel it gives.
float getThrowSetpoint(int axis)
{
    return sp.throwSetpoint[axis];
}

// MANUAL: the stick path of DAMPED without the gyro, stick_throw % of the PASSTHROUGH throw at
// full stick, shaped by the shared axis expo. Built from sp.deflection (smoothing, yaw range and response
// limit applied, before the setpoint boost kick). Not attenuated by TPA/SPA: MANUAL is the
// bail-out mode. Until the throws, this was Kf times the rates curve, so F and the rates changed
// MANUAL's travel.
float getManualDeflection(int axis)
{
    return constrainf(getStickThrow(axis) * (applyThrowExpo(axis, sp.deflection[axis]) +
                                              applyThrowExpo(axis, sp.trimDeflection[axis])), -1.0f, 1.0f);
}

// Surface offset from the captured radio trim, in the same units as a stabilized mixer input:
// the DAMPED throw the trim alone would give. pid.c adds it to the stabilized output so the
// leveling/hold layers keep the trimmed surface while their control law sees a centred stick.
float getTrimSurfaceOffset(int axis)
{
    return getStickThrow(axis) * applyThrowExpo(axis, sp.trimDeflection[axis]);
}

// The stick for the thrust vector gimbal: full stick gives what the TV loop's feedforward gives at
// the full-stick rate, shaped by the shared axis expo. Used by MANUAL with bidirectional (4D)
// throttle, where the gimbal is the main control near the hover. Without the captured radio trim,
// which belongs to the surfaces.
#define TV_MANUAL_MIN_THROW     0.30f   // full-stick gimbal travel left with a TV F near 0

float getTvManualDeflection(int axis)
{
    const float fullThrow = fmaxf(tvPidGetFeedforward(axis, getSetpointFullRate(axis)), TV_MANUAL_MIN_THROW);

    return constrainf(applyThrowExpo(axis, sp.deflection[axis]) * fullThrow, -1.0f, 1.0f);
}

static float setpointResponseAccel(int axis, float value)
{
    sp.limited[axis] += limitf((value - sp.limited[axis]) * sp.responseFactor[axis], sp.responseAccel[axis]);

    return sp.limited[axis];
}

static float setpointAutoSmoothingCutoff(float frameTimeUs)
{
    float cutoff = 0;

    if (frameTimeUs > 0) {
        cutoff = sp.smoothingFactor / frameTimeUs;
    }

    return constrainf(cutoff, SP_SMOOTHING_FILTER_MIN_HZ, SP_SMOOTHING_FILTER_MAX_HZ);
}

void setpointUpdateTiming(float frameTimeUs)
{
    const uint16_t cutoff = setpointAutoSmoothingCutoff(frameTimeUs);

    if (sp.smoothingCutoff != cutoff) {
        for (int i = 0; i < 3; i++) {
            filterUpdate(&sp.smoothingFilter[i], cutoff, pidGetPidFrequency());
        }
        sp.smoothingCutoff = cutoff;
    }
}

INIT_CODE void setpointInitProfile(void)
{
    sp.throwConfig = throwConfigs(getCurrentControlRateProfileIndex());

    for (int i = 0; i < 3; i++) {
        if (currentControlRateProfile->response_time[i]) {
            const float cutoff = 500.0f / currentControlRateProfile->response_time[i];
            sp.responseFactor[i] = pt1FilterGain(cutoff, pidGetPidFrequency());
        }
        else {
            sp.responseFactor[i] = 1;
        }

        if (currentControlRateProfile->accel_limit[i]) {
            sp.responseAccel[i] = 1000.0f / currentControlRateProfile->accel_limit[i] * pidGetDT();
        }
        else {
            sp.responseAccel[i] = 1;
        }

        sp.boostGain[i] = currentControlRateProfile->setpoint_boost_gain[i] * SP_BOOST_SCALE;
        difFilterUpdate(&sp.boostFilter[i], currentControlRateProfile->setpoint_boost_cutoff[i], pidGetPidFrequency());
    }

    sp.yawDynamicCeilingGain = currentControlRateProfile->yaw_dynamic_ceiling_gain * DYNAMIC_DEADBAND_SCALE;
    sp.yawDynamicDeadbandGain = currentControlRateProfile->yaw_dynamic_deadband_gain * DYNAMIC_DEADBAND_SCALE;

    difFilterUpdate(&sp.yawDynamicSepointDiff, currentControlRateProfile->yaw_dynamic_deadband_cutoff, pidGetPidFrequency());
    pt1FilterUpdate(&sp.yawDynamicSepointLPF, currentControlRateProfile->yaw_dynamic_deadband_filter / 10.0f, pidGetPidFrequency());
}

INIT_CODE void setpointInit(void)
{
    sp.smoothingFactor = 25e6f / constrain(rcControlsConfig()->rc_smoothness, 1, 250);
    sp.smoothingCutoff = SP_SMOOTHING_FILTER_MAX_HZ;

    for (int i = 0; i < 3; i++) {
        lowpassFilterInit(&sp.smoothingFilter[i], LPF_PT3, SP_SMOOTHING_FILTER_MAX_HZ, pidGetPidFrequency(), LPF_UPDATE);
        difFilterInit(&sp.boostFilter[i], currentControlRateProfile->setpoint_boost_cutoff[i], pidGetPidFrequency());
    }
    difFilterInit(&sp.yawDynamicSepointDiff, currentControlRateProfile->yaw_dynamic_deadband_cutoff, pidGetPidFrequency());
    pt1FilterInit(&sp.yawDynamicSepointLPF, currentControlRateProfile->yaw_dynamic_deadband_filter / 10.0f, pidGetPidFrequency());

    airborneInit();
    setpointInitProfile();
}

static float applyYawDynamicRange(float setpoint)
{
    const float spdiff = difFilterApply(&sp.yawDynamicSepointDiff, setpoint);
    const float factor = pt1FilterApply(&sp.yawDynamicSepointLPF, fabsf(spdiff));

    sp.yawDynamicCeiling = constrainf(factor  * sp.yawDynamicCeilingGain, 0, DYNAMIC_CEILING_LIMIT);
    sp.yawDynamicDeadband = constrainf(factor  * sp.yawDynamicDeadbandGain, 0, DYNAMIC_DEADBAND_LIMIT);

    const float point = fapplyDeadband(setpoint, sp.yawDynamicDeadband);
    const float range = 1.0f - sp.yawDynamicDeadband - sp.yawDynamicCeiling;

    setpoint = limitf(point / range, 1.0f);

    return setpoint;
}

void setpointUpdate(void)
{
    float SP[3];
    float controlSP[3];

    for (int axis = 0; axis < 3; axis++) {
        SP[axis] = getRcDeflection(axis);
        controlSP[axis] = getRcControlDeflection(axis);
        DEBUG_AXIS(SETPOINT, axis, 0, SP[axis] * 1000);
    }

    airborneUpdate(controlSP);

    // rcCommand[YAW] CW direction is positive, while gyro[YAW] is negative
    SP[FD_YAW] = -SP[FD_YAW];

    for (int axis = 0; axis < 3; axis++) {
        SP[axis] = constrainf(filterApply(&sp.smoothingFilter[axis], SP[axis]), -1.0f, 1.0f);
        DEBUG_AXIS(SETPOINT, axis, 1, SP[axis] * 1000);
    }

    // Take the captured trim offset out after the smoothing so a capture never moves the stick
    // path through the filter; sp.deflection and the setpoint are then the pilot's stick alone.
    for (int axis = 0; axis < 3; axis++) {
        const float trim = (axis == FD_YAW) ? -getRcTrimDeflection(axis) : getRcTrimDeflection(axis);
        sp.trimDeflection[axis] = trim;
        SP[axis] = constrainf(SP[axis] - trim, -1.0f, 1.0f);
    }

    // Failsafe replaces the receiver channels: no pilot demand, but the trim surface offset
    // stays on the surfaces like any other aircraft property.
    if (!isRcPilotDemandValid()) {
        for (int axis = 0; axis < 3; axis++) {
            SP[axis] = 0.0f;
        }
    }

    SP[FD_YAW] = applyYawDynamicRange(SP[FD_YAW]);
    DEBUG_AXIS(SETPOINT, FD_YAW, 2, SP[FD_YAW] * 1000);

    for (int axis = 0; axis < 3; axis++) {
        SP[axis] = sp.deflection[axis] = setpointResponseAccel(axis, SP[axis]);
        DEBUG_AXIS(SETPOINT, axis, 3, SP[axis] * 1000);

        SP[axis] += difFilterApply(&sp.boostFilter[axis], SP[axis]) * sp.boostGain[axis];
        DEBUG_AXIS(SETPOINT, axis, 4, SP[axis]);

        // The throw path takes the stick before the boost, as MANUAL does (getManualDeflection()):
        // the boost belongs to the rate command, and DAMPED moves the surface by exactly the throw
        sp.throwSetpoint[axis] = getSetpointFullRate(axis) * applyThrowExpo(axis, sp.deflection[axis]);
        DEBUG_AXIS(SETPOINT, axis, 6, sp.throwSetpoint[axis]);
    }

    SP[FD_ROLL] = applyRatesCurve(FD_ROLL, SP[FD_ROLL]);
    SP[FD_PITCH] = applyRatesCurve(FD_PITCH, SP[FD_PITCH]);

    DEBUG_AXIS(SETPOINT, FD_ROLL, 5, SP[FD_ROLL]);
    DEBUG_AXIS(SETPOINT, FD_PITCH, 5, SP[FD_PITCH]);

    SP[FD_YAW] = applyRatesCurve(FD_YAW, SP[FD_YAW]);
    DEBUG_AXIS(SETPOINT, FD_YAW, 5, SP[FD_YAW]);

    for (int axis = 0; axis < 3; axis++) {
        sp.setpoint[axis] = SP[axis];
        DEBUG_AXIS(SETPOINT, axis, 7, SP[axis] * 1000);
    }
}
