/*
 * This file is part of Wingflight.
 *
 * Wingflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Wingflight is distributed in the hope that it will be useful,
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

#ifdef USE_ACC

#include "build/debug.h"

#include "common/axis.h"
#include "common/maths.h"

#include "flight/airborne.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/setpoint.h"

#include "aal.h"

// ADAPTIVE ATTITUDE LOCK: the cascaded variant (the correction feeds the rate setpoint).
//
// The aircraft flies on the RATE base mode (pid.c forces it while the lock is engaged). On top of
// the pilot's rate command, a spring pulls the aircraft towards a reference attitude q_ref:
//
//   q_ref  <- q_ref (x) exp(0.5 * omega_cmd * dT)     the stick moves the reference
//   e      =  rotation_vector(conj(q_est) (x) q_ref)  body-frame error, shortest path
//   e_i    <- e_i * (1 - relax_i * dT / relax_time)   anchor relaxes towards q_est
//   |e|    <= max_error                               bounded stored error, not just output
//   rate_i =  setpoint_i + a_i * gain_i * e_i         |correction| <= max_rate
//
// a_i is the per-axis spring authority: 1 inside the deadband, falling to authority_min at full
// stick as a_min + (1 - a_min) * (1 - x)^2. relax_i = 1 - a_i, so a centred stick keeps the whole
// reference and full stick tracks the aircraft with time constant relax_time. The reference is
// advanced with the same first-order step the IMU uses on the gyro (imuMahonyAHRSupdate), in the
// same body frame as the PID setpoint, so while the aircraft follows the stick exactly the error
// stays at zero; the error is the attitude-space integral of (setpoint - gyro).
//
// Unlike ATT HOLD (hold_engine.c) there is no track/freeze state machine: the reference is
// always integrated, so a release needs no settle-then-capture and a stopped stick stops the
// reference where it is. The stored error is bounded and relaxed instead of being given up on by
// stall or lost-target timers; with max_error under 90 degrees the shortest-path error can never
// flip sides.
//
// The rate loop's I-term is off on all axes while the lock is engaged (pid.c), so the spring and
// the rate PD are the only feedback: no hidden integral can wind up behind the bounded error. A
// steady disturbance is held with a small steady error; there is no separate bias path yet.

// Spring strength before takeoff, as angleModeApply and ATT HOLD use, so the mode can be tested on
// the bench without snapping at full strength. The reference also relaxes at the full rate there,
// so nothing builds up while the aircraft sits on the ground.
#define AAL_GROUND_SCALE        0.25f

#define AAL_SMALL_ANGLE         1e-6f

enum {
    AAL_FLAG_CLAMPED   = BIT(0),
    AAL_FLAG_SATURATED = BIT(1),
    AAL_FLAG_GROUND    = BIT(2),
};

typedef struct {
    bool        active;
    float       gain[3];        // deg/s per degree
    float       deadband;       // 0..1 stick
    float       authorityMin;   // 0..1
    float       maxError;       // rad
    float       relaxTime;      // s
    float       captureTime;    // s
    float       maxRate;        // deg/s
    float       capture;        // 0..1, spring fade-in after engaging
    float       errorRad[3];    // body-frame error after relax and bound
    float       authority[3];
    float       relax[3];
    float       rate[3];        // correction rate, deg/s
    uint8_t     flags[3];
    quaternion  qRef;
} aalState_t;

static FAST_DATA_ZERO_INIT aalState_t aal;

INIT_CODE void aalInit(const aalConfig_t *config)
{
    for (int i = 0; i < 3; i++) {
        aal.gain[i] = MIN(config->gain[i], AAL_GAIN_MAX) / 10.0f;
    }
    aal.deadband = MIN(config->deadband, 100) / 100.0f;
    aal.authorityMin = MIN(config->authority_min, 100) / 100.0f;
    aal.maxError = DEGREES_TO_RADIANS(constrain(config->max_error, AAL_MAX_ERROR_MIN, AAL_MAX_ERROR_MAX));
    aal.relaxTime = MAX(config->relax_time, AAL_RELAX_TIME_MIN) / 100.0f;
    aal.captureTime = MIN(config->capture_time, AAL_CAPTURE_TIME_MAX) / 1000.0f;
    aal.maxRate = constrain(config->max_rate, AAL_MAX_RATE_MIN, AAL_MAX_RATE_MAX);
}

static void aalReset(void)
{
    getQuaternion(&aal.qRef);
    aal.capture = 0.0f;

    for (int i = 0; i < 3; i++) {
        aal.errorRad[i] = 0.0f;
        aal.authority[i] = 1.0f;
        aal.relax[i] = 0.0f;
        aal.rate[i] = 0.0f;
        aal.flags[i] = 0;
    }
}

void aalSetState(bool state)
{
    if (state && !aal.active) {
        aalReset();
    }

    aal.active = state;
}

bool aalIsActive(void)
{
    return aal.active;
}

static void quatNormalize(quaternion *q)
{
    const float norm = sqrtf(sq(q->w) + sq(q->x) + sq(q->y) + sq(q->z));

    if (norm > AAL_SMALL_ANGLE) {
        q->w /= norm;
        q->x /= norm;
        q->y /= norm;
        q->z /= norm;
    }
}

// Axis times angle (rad) of a unit quaternion with w >= 0
STATIC_UNIT_TESTED void aalQuatToRotationVector(const quaternion *q, float v[3])
{
    const float s = sqrtf(sq(q->x) + sq(q->y) + sq(q->z));
    const float scale = (s > AAL_SMALL_ANGLE) ? 2.0f * atan2_approx(s, q->w) / s : 2.0f;

    v[0] = q->x * scale;
    v[1] = q->y * scale;
    v[2] = q->z * scale;
}

STATIC_UNIT_TESTED void aalRotationVectorToQuat(const float v[3], quaternion *q)
{
    const float angle = sqrtf(sq(v[0]) + sq(v[1]) + sq(v[2]));

    if (angle > AAL_SMALL_ANGLE) {
        const float half = 0.5f * angle;
        const float s = sin_approx(half) / angle;
        q->w = cos_approx(half);
        q->x = v[0] * s;
        q->y = v[1] * s;
        q->z = v[2] * s;
    } else {
        q->w = 1.0f;
        q->x = 0.5f * v[0];
        q->y = 0.5f * v[1];
        q->z = 0.5f * v[2];
    }

    quatNormalize(q);
}

// Spring authority for a stick deflection
STATIC_UNIT_TESTED float aalAuthority(float deflection, float deadband, float authorityMin)
{
    const float span = 1.0f - deadband;
    const float x = (span > 0.0f) ? constrainf((fabsf(deflection) - deadband) / span, 0.0f, 1.0f) :
                                    (fabsf(deflection) > deadband ? 1.0f : 0.0f);

    return authorityMin + (1.0f - authorityMin) * sq(1.0f - x);
}

static void aalUpdate(void)
{
    const float dT = pidGetDT();

    if (!isAttitudeEstimateReady()) {
        aalReset();
        return;
    }

    const bool airborne = isAirborne();

    aal.capture = (aal.captureTime > 0.0f) ? MIN(aal.capture + dT / aal.captureTime, 1.0f) : 1.0f;

    // Advance the reference by the pilot's rate command: the same body-frame first-order step
    // as the IMU's gyro integration, so q_ref and q_est move alike while the aircraft follows
    // the stick. getSetpoint() is the RATE command, which the lock flies on.
    const float gx = 0.5f * dT * DEGREES_TO_RADIANS(getSetpoint(FD_ROLL));
    const float gy = 0.5f * dT * DEGREES_TO_RADIANS(getSetpoint(FD_PITCH));
    const float gz = 0.5f * dT * DEGREES_TO_RADIANS(getSetpoint(FD_YAW));

    const quaternion r = aal.qRef;
    aal.qRef.w += -r.x * gx - r.y * gy - r.z * gz;
    aal.qRef.x +=  r.w * gx + r.y * gz - r.z * gy;
    aal.qRef.y +=  r.w * gy - r.x * gz + r.z * gx;
    aal.qRef.z +=  r.w * gz + r.x * gy - r.y * gx;
    quatNormalize(&aal.qRef);

    // Body-frame error from the estimate to the reference, shortest path
    quaternion qEst;
    getQuaternion(&qEst);

    quaternion qEstConj = { .w = qEst.w, .x = -qEst.x, .y = -qEst.y, .z = -qEst.z };
    quaternion qError;
    imuQuaternionMultiplication(&qEstConj, &aal.qRef, &qError);

    if (qError.w < 0.0f) {
        qError.w = -qError.w;
        qError.x = -qError.x;
        qError.y = -qError.y;
        qError.z = -qError.z;
    }

    float e[3];
    aalQuatToRotationVector(&qError, e);

    // Relax the anchor towards the estimate per axis on the body-frame error vector: by the stick
    // (1 - authority), fully on the ground, and fully while the mixer is saturated on that axis,
    // where more correction is unattainable and stored error would only come back as a kick.
    bool rebase = false;

    for (int i = 0; i < 3; i++) {
        aal.authority[i] = aalAuthority(getDeflection(i), aal.deadband, aal.authorityMin);
        aal.flags[i] = 0;

        float relax = 1.0f - aal.authority[i];
        if (!airborne) {
            relax = 1.0f;
            aal.flags[i] |= AAL_FLAG_GROUND;
        }
        if (pidAxisSaturated(i)) {
            relax = 1.0f;
            aal.flags[i] |= AAL_FLAG_SATURATED;
        }
        aal.relax[i] = relax;

        if (relax > 0.0f) {
            e[i] -= e[i] * MIN(relax * dT / aal.relaxTime, 1.0f);
            rebase = true;
        }
    }

    // Bound the stored error itself, so a large correction can never come back later
    const float magnitude = sqrtf(sq(e[0]) + sq(e[1]) + sq(e[2]));
    if (magnitude > aal.maxError) {
        const float scale = aal.maxError / magnitude;
        for (int i = 0; i < 3; i++) {
            e[i] *= scale;
            aal.flags[i] |= AAL_FLAG_CLAMPED;
        }
        rebase = true;
    }

    // Move the reference to match the relaxed, bounded error. Left alone otherwise, so a long
    // lock with centred sticks does not accumulate rounding loop after loop.
    if (rebase) {
        quaternion qKeep;
        aalRotationVectorToQuat(e, &qKeep);
        imuQuaternionMultiplication(&qEst, &qKeep, &aal.qRef);
        quatNormalize(&aal.qRef);
    }

    // Spring: correction rate per axis, faded in after engaging and reduced on the ground, with
    // its magnitude clamped as one vector so the clamp keeps the direction of the correction
    const float strength = aal.capture * (airborne ? 1.0f : AAL_GROUND_SCALE);
    float rateMagnitude = 0.0f;

    for (int i = 0; i < 3; i++) {
        aal.errorRad[i] = e[i];
        aal.rate[i] = strength * aal.authority[i] * aal.gain[i] * RADIANS_TO_DEGREES(e[i]);
        rateMagnitude += sq(aal.rate[i]);
    }

    rateMagnitude = sqrtf(rateMagnitude);
    if (rateMagnitude > aal.maxRate) {
        const float scale = aal.maxRate / rateMagnitude;
        for (int i = 0; i < 3; i++) {
            aal.rate[i] *= scale;
        }
    }
}

float aalApply(int axis, float pidSetpoint)
{
    if (!aal.active) {
        return pidSetpoint;
    }

    if (axis == FD_ROLL) {
        aalUpdate();
    }

    const float setpoint = pidSetpoint + aal.rate[axis];

    DEBUG_AXIS(AAL, axis, 0, lrintf(setpoint));
    DEBUG_AXIS(AAL, axis, 1, lrintf(constrainf(RADIANS_TO_DEGREES(aal.errorRad[axis]) * 10.0f, -32767.0f, 32767.0f)));
    DEBUG_AXIS(AAL, axis, 2, lrintf(aal.authority[axis] * 1000.0f));
    DEBUG_AXIS(AAL, axis, 3, lrintf(constrainf(aal.rate[axis] * 10.0f, -32767.0f, 32767.0f)));
    DEBUG_AXIS(AAL, axis, 4, lrintf(aal.relax[axis] * 1000.0f));
    DEBUG_AXIS(AAL, axis, 5, lrintf(aal.capture * 1000.0f));
    DEBUG_AXIS(AAL, axis, 6, aal.flags[axis]);

    return setpoint;
}

#endif
