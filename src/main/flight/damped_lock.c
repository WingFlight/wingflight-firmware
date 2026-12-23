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
#include "common/utils.h"

#include "config/config.h"

#include "flight/airborne.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/setpoint.h"

#include "damped_lock.h"

// DAMPED lock: a light attitude lock on top of the DAMPED base mode, set by one value,
// damped_lock (0 = off, plain DAMPED; higher = more lock).
//
// The stick, the throws and the radio trim drive the surfaces exactly as in DAMPED. On top, a
// capped surface correction pulls the aircraft back towards a held attitude q_ref:
//
//   e      =  rotation_vector(conj(q_est) (x) q_ref)   body-frame error, shortest path
//   e_i    <- e_i * (1 - k_i * dT)                     the held attitude lets go towards q_est
//   u_i    =  s * a_i * w_i * CAP * tanh(GAIN * e_i / CAP)
//
// s is the strength (damped_lock / 100), scaling the gain and the cap together, so at 100 the
// lock gives GAIN of surface travel per degree, easing into CAP. a_i is the per-axis stick
// authority: 1 inside the deadband, falling to 0 at full stick as (1 - x)^2. w_i is how far the
// axis is flown on plain DAMPED (pid.c): 0 where RATE, leveling or a hold closes the loop.
// The held attitude lets go at k_i = 1 / leak_time + (1 - a_i * w_i) / relax_time: a centred
// stick holds the attitude, a deflected stick (or another layer flying the axis) has the held
// attitude follow the aircraft, and always, at any stick, it lets go with time constant leak_time.
//
// The leak is what keeps the radio trim in charge. A gust or a bump is resisted for the first
// second or two. A steady disturbance, an out-of-trim surface or a trim click, is resisted at
// first and then let go, so the drift still shows (slower) and the trim still fixes it, and in
// steady flight the correction fades to zero: the surfaces sit at stick plus trim, with nothing
// stored behind them. There is no integral anywhere.
//
// The held attitude is a quaternion and the error a body-frame rotation vector, so the lock
// works the same at any attitude, inverted and knife-edge included, and per-axis letting go
// never builds Euler angles.
//
// Heading is not held. Each loop the held attitude first takes on the aircraft's heading change
// (its twist about the earth vertical), so the lock holds bank and nose angle only. Without this,
// a banked turn with the rudder centred reads as an error that never goes away (the turn adds it
// as fast as the leak removes it), and the lock would push rudder and elevator against every
// turn. A gust that only swings the heading is left to the gyro damping. Near vertical flight the
// body roll axis lines up with the earth vertical, so the heading release fades out there, and
// roll stays held on a vertical line.

// The correction at damped_lock = 100: surface travel per degree of error, and the cap it eases
// into (1.0 = full travel). Both scale with the strength.
#define DAMPED_LOCK_GAIN_MAX     0.04f
#define DAMPED_LOCK_CAP_MAX      0.30f

// Lock strength before takeoff, as angleModeApply and ATT HOLD use, so the lock can be tested on
// the bench without full-strength surface kicks. The held attitude also follows the aircraft at
// the relax rate there, so nothing builds up while the aircraft sits on the ground.
#define DAMPED_LOCK_GROUND_SCALE 0.25f

// The stored error is bounded well short of the 180 degrees where the shortest path flips side.
// The correction is long saturated at the cap by then.
#define DAMPED_LOCK_MAX_ERROR_DEG 60.0f

#define DAMPED_LOCK_SMALL_ANGLE  1e-6f

// Heading release by how vertical the body roll axis is (sine of its angle to the horizon):
// full below 60 degrees, none above 80
#define DAMPED_LOCK_HEADING_FULL  0.866f
#define DAMPED_LOCK_HEADING_NONE  0.985f

enum {
    DAMPED_LOCK_FLAG_CLAMPED   = BIT(0),
    DAMPED_LOCK_FLAG_SATURATED = BIT(1),
    DAMPED_LOCK_FLAG_GROUND    = BIT(2),
};

typedef struct {
    bool        enabled;
    bool        holding;        // q_ref is valid
    float       strength;       // 0..1
    float       leakRate;       // 1/s
    float       relaxRate;      // 1/s
    float       deadband;       // 0..1 stick
    float       weight[3];      // last weight pid.c passed for each axis
    float       errorRad[3];    // body-frame error after letting go
    float       authority[3];   // stick authority times weight
    float       letGo[3];       // 1/s applied this loop
    float       surface[3];     // the correction
    uint8_t     flags[3];
    quaternion  qRef;
} dampedLockState_t;

static FAST_DATA_ZERO_INIT dampedLockState_t lock;

INIT_CODE void dampedLockInit(const dampedLockConfig_t *config)
{
    lock.strength = MIN(config->strength, DAMPED_LOCK_MAX) / 100.0f;
    lock.leakRate = 10.0f / MAX(config->leak_time, DAMPED_LOCK_LEAK_TIME_MIN);
    lock.relaxRate = 100.0f / MAX(config->relax_time, DAMPED_LOCK_RELAX_TIME_MIN);
    lock.deadband = MIN(config->deadband, 100) / 100.0f;
}

int get_ADJUSTMENT_DAMPED_LOCK(void)
{
    return dampedLockConfigs(getCurrentPidProfileIndex())->strength;
}

void set_ADJUSTMENT_DAMPED_LOCK(int value)
{
    dampedLockConfigsMutable(getCurrentPidProfileIndex())->strength = constrain(value, 0, DAMPED_LOCK_MAX);
    lock.strength = constrain(value, 0, DAMPED_LOCK_MAX) / 100.0f;
}

static void dampedLockReset(void)
{
    lock.holding = false;

    for (int i = 0; i < 3; i++) {
        lock.errorRad[i] = 0.0f;
        lock.authority[i] = 0.0f;
        lock.letGo[i] = 0.0f;
        lock.surface[i] = 0.0f;
        lock.flags[i] = 0;
    }
}

void dampedLockSetState(bool enabled)
{
    if (!enabled) {
        dampedLockReset();
    }

    lock.enabled = enabled;
}

static void quatNormalize(quaternion *q)
{
    const float norm = sqrtf(sq(q->w) + sq(q->x) + sq(q->y) + sq(q->z));

    if (norm > DAMPED_LOCK_SMALL_ANGLE) {
        q->w /= norm;
        q->x /= norm;
        q->y /= norm;
        q->z /= norm;
    }
}

// The error goes through quaternion -> rotation vector -> quaternion every loop, so these use the
// exact library functions: the _approx ones carry a gain error near 1e-4 per round trip, as large
// as the leak's own step at fast loop rates, which would slow or stall the let-go.

// Axis times angle (rad) of a unit quaternion with w >= 0
STATIC_UNIT_TESTED void dampedLockQuatToRotationVector(const quaternion *q, float v[3])
{
    const float s = sqrtf(sq(q->x) + sq(q->y) + sq(q->z));
    const float scale = (s > DAMPED_LOCK_SMALL_ANGLE) ? 2.0f * atan2f(s, q->w) / s : 2.0f;

    v[0] = q->x * scale;
    v[1] = q->y * scale;
    v[2] = q->z * scale;
}

STATIC_UNIT_TESTED void dampedLockRotationVectorToQuat(const float v[3], quaternion *q)
{
    const float angle = sqrtf(sq(v[0]) + sq(v[1]) + sq(v[2]));

    if (angle > DAMPED_LOCK_SMALL_ANGLE) {
        const float half = 0.5f * angle;
        const float s = sinf(half) / angle;
        q->w = cosf(half);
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

// Have the held attitude take on the aircraft's heading change since the last loop: the twist
// about the earth vertical of the earth-frame rotation from q_ref to q_est (swing-twist), scaled
// by how far heading is released at this attitude
STATIC_UNIT_TESTED void dampedLockFollowHeading(const quaternion *qEst, quaternion *qRef)
{
    // Earth-frame vertical component of the body roll axis; 1 is nose straight up or down
    const float noseVertical = fabsf(2.0f * (qEst->x * qEst->z - qEst->w * qEst->y));
    const float release = constrainf((DAMPED_LOCK_HEADING_NONE - noseVertical) /
                                     (DAMPED_LOCK_HEADING_NONE - DAMPED_LOCK_HEADING_FULL), 0.0f, 1.0f);
    if (release <= 0.0f) {
        return;
    }

    // d = q_est (x) conj(q_ref), the earth-frame rotation from the held attitude to the estimate
    quaternion refConj = { .w = qRef->w, .x = -qRef->x, .y = -qRef->y, .z = -qRef->z };
    quaternion d;
    imuQuaternionMultiplication((quaternion *)qEst, &refConj, &d);

    // Its twist about earth Z: (w, 0, 0, z) normalised, the short way round. Undefined for a
    // half-turn swing.
    if (d.w < 0.0f) {
        d.w = -d.w;
        d.z = -d.z;
    }
    const float norm = sqrtf(sq(d.w) + sq(d.z));
    if (norm < DAMPED_LOCK_SMALL_ANGLE) {
        return;
    }

    const float half = release * atan2f(d.z, d.w);
    quaternion twist = { .w = cosf(half), .x = 0.0f, .y = 0.0f, .z = sinf(half) };
    quaternion out;
    imuQuaternionMultiplication(&twist, qRef, &out);
    *qRef = out;
    quatNormalize(qRef);
}

// Lock authority for a stick deflection: 1 inside the deadband, 0 at full stick
STATIC_UNIT_TESTED float dampedLockAuthority(float deflection, float deadband)
{
    const float span = 1.0f - deadband;
    const float x = (span > 0.0f) ? constrainf((fabsf(deflection) - deadband) / span, 0.0f, 1.0f) :
                                    (fabsf(deflection) > deadband ? 1.0f : 0.0f);

    return sq(1.0f - x);
}

static void dampedLockUpdate(void)
{
    // Off, or no attitude to hold: keep nothing, so turning it up (an adjustment in flight)
    // starts from the attitude at that moment
    if (lock.strength <= 0.0f || !isAttitudeEstimateReady()) {
        dampedLockReset();
        return;
    }

    quaternion qEst;
    getQuaternion(&qEst);

    if (!lock.holding) {
        lock.qRef = qEst;
        lock.holding = true;
    }

    const float dT = pidGetDT();
    const bool airborne = isAirborne();

    dampedLockFollowHeading(&qEst, &lock.qRef);

    // Body-frame error from the estimate to the held attitude, shortest path
    quaternion qEstConj = { .w = qEst.w, .x = -qEst.x, .y = -qEst.y, .z = -qEst.z };
    quaternion qError;
    imuQuaternionMultiplication(&qEstConj, &lock.qRef, &qError);

    if (qError.w < 0.0f) {
        qError.w = -qError.w;
        qError.x = -qError.x;
        qError.y = -qError.y;
        qError.z = -qError.z;
    }

    float e[3];
    dampedLockQuatToRotationVector(&qError, e);

    // Let go per axis on the body-frame error vector: always at the leak rate, plus at the relax
    // rate as far as the stick or another layer has the axis (1 - authority), fully on the
    // ground and while the mixer is saturated on that axis, where more correction is
    // unattainable and stored error would come back as a kick
    for (int i = 0; i < 3; i++) {
        lock.authority[i] = dampedLockAuthority(getDeflection(i), lock.deadband) * lock.weight[i];
        lock.flags[i] = 0;

        float relax = 1.0f - lock.authority[i];
        if (!airborne) {
            relax = 1.0f;
            lock.flags[i] |= DAMPED_LOCK_FLAG_GROUND;
        }
        if (pidAxisSaturated(i)) {
            relax = 1.0f;
            lock.flags[i] |= DAMPED_LOCK_FLAG_SATURATED;
        }

        lock.letGo[i] = lock.leakRate + relax * lock.relaxRate;
        e[i] -= e[i] * MIN(lock.letGo[i] * dT, 1.0f);
    }

    const float maxError = DEGREES_TO_RADIANS(DAMPED_LOCK_MAX_ERROR_DEG);
    const float magnitude = sqrtf(sq(e[0]) + sq(e[1]) + sq(e[2]));
    if (magnitude > maxError) {
        const float scale = maxError / magnitude;
        for (int i = 0; i < 3; i++) {
            e[i] *= scale;
            lock.flags[i] |= DAMPED_LOCK_FLAG_CLAMPED;
        }
    }

    // Move the held attitude to match: q_ref = q_est (x) q(e)
    quaternion qKeep;
    dampedLockRotationVectorToQuat(e, &qKeep);
    imuQuaternionMultiplication(&qEst, &qKeep, &lock.qRef);
    quatNormalize(&lock.qRef);

    // Capped surface correction: linear at the gain for small errors, easing into the cap
    const float strength = lock.strength * (airborne ? 1.0f : DAMPED_LOCK_GROUND_SCALE);

    for (int i = 0; i < 3; i++) {
        lock.errorRad[i] = e[i];
        lock.surface[i] = strength * lock.authority[i] * DAMPED_LOCK_CAP_MAX *
                          tanhf(DAMPED_LOCK_GAIN_MAX * RADIANS_TO_DEGREES(e[i]) / DAMPED_LOCK_CAP_MAX);
    }
}

float dampedLockApply(int axis, float weight)
{
    lock.weight[axis] = constrainf(weight, 0.0f, 1.0f);

    if (!lock.enabled) {
        return 0.0f;
    }

    if (axis == FD_ROLL) {
        dampedLockUpdate();
    }

    DEBUG_AXIS(DAMPED_LOCK, axis, 0, lrintf(lock.surface[axis] * 1000.0f));
    DEBUG_AXIS(DAMPED_LOCK, axis, 1, lrintf(constrainf(RADIANS_TO_DEGREES(lock.errorRad[axis]) * 10.0f, -32767.0f, 32767.0f)));
    DEBUG_AXIS(DAMPED_LOCK, axis, 2, lrintf(lock.authority[axis] * 1000.0f));
    DEBUG_AXIS(DAMPED_LOCK, axis, 3, lrintf(lock.letGo[axis] * 100.0f));
    DEBUG_AXIS(DAMPED_LOCK, axis, 4, lock.flags[axis]);
    DEBUG_AXIS(DAMPED_LOCK, axis, 5, lrintf(lock.strength * 100.0f));

    return lock.surface[axis];
}

#endif
