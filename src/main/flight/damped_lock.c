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

#include "flight/airborne.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/setpoint.h"
#include "flight/trim_capture.h"

#include "damped_lock.h"

// DAMPED lock: a light attitude lock on top of the DAMPED base mode, set by one value,
// damped_lock (0 = off, plain DAMPED; higher = more lock).
//
// Store a body-frame rotation error, integrated from the same filtered gyro as the IMU.
// The estimate supplies only the vertical for heading release. Accelerometer corrections
// must not turn into surface commands. A steady angle error leaks away, but a continuing
// rotation (for example from a trim offset) can maintain an error against that leak.
#define DAMPED_LOCK_FADE_TIME 0.3f

// The correction at damped_lock = 100: surface travel per degree of error, and the cap it eases
// into (1.0 = full travel). Both scale with the strength. Sized from flight logs: 0.04 and 0.30
// held far too hard over most of the range.
#define DAMPED_LOCK_GAIN_MAX     0.0028f
#define DAMPED_LOCK_CAP_MAX      0.021f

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
    bool        holding;
    float       profileStrength;
    bool        knobAssigned;   // false: the profile strength applies as it is
    float       knob;           // 0..1 over the receiver span
    float       strength;       // 0..1
    float       leakRate;       // 1/s
    float       relaxRate;      // 1/s
    float       deadband;       // 0..1 stick
    float       modeWeight;     // fades independently of the rate PID
    float       effective;      // includes the ground scale
    float       errorRad[3];    // body-frame error after letting go
    float       authority[3];   // stick authority times weight
    float       authorityFrom[3]; // authority before a trim capture, faded to the new value
    float       authorityFade;  // 0..1 through the trim-capture authority fade
    bool        authorityFading;
    uint32_t    trimRevision;   // trimCaptureGetRevision() the authority was computed for
    float       letGo[3];       // 1/s applied this loop
    float       turnRate[3];    // deg/s, the smoothed turn without its heading part
    float       surface[3];     // the correction
    uint8_t     flags[3];
} dampedLockState_t;

static FAST_DATA_ZERO_INIT dampedLockState_t lock;

// Adjustment 126 is model-wide. Reapply its position on a profile switch
// without ever writing the result back to either profile.
static void applyKnob(void)
{
    lock.strength = lock.knobAssigned ? lock.knob : lock.profileStrength;
}

void dampedLockSetKnob(int pulse)
{
    if (pulse < 800 || pulse > 2200) {
        return;
    }
    // 988..2012 us with a small margin, so both ends of the travel are reached
    lock.knob = constrainf((pulse - 998) / 1004.0f, 0.0f, 1.0f);
    lock.knobAssigned = true;
    applyKnob();
}

void dampedLockReleaseKnob(void)
{
    // Only on the change: a stepped adjustment must keep its value otherwise
    if (lock.knobAssigned) {
        lock.knobAssigned = false;
        applyKnob();
    }
}

INIT_CODE void dampedLockInit(const dampedLockConfig_t *config)
{
    lock.profileStrength = MIN(config->strength, DAMPED_LOCK_MAX) / 100.0f;
    applyKnob();
    lock.leakRate = 10.0f / MAX(config->leak_time, DAMPED_LOCK_LEAK_TIME_MIN);
    lock.relaxRate = 100.0f / MAX(config->relax_time, DAMPED_LOCK_RELAX_TIME_MIN);
    lock.deadband = MIN(config->deadband, 100) / 100.0f;
}

int get_ADJUSTMENT_DAMPED_LOCK(void)
{
    return lrintf(lock.strength * 100);
}

void set_ADJUSTMENT_DAMPED_LOCK(int value)
{
    // Stepped adjustments last until the next profile load.
    lock.knobAssigned = false;
    lock.strength = constrain(value, 0, DAMPED_LOCK_MAX) / 100.0f;
}

static void dampedLockReset(void)
{
    lock.holding = false;
    lock.effective = 0;
    lock.authorityFading = false;
    lock.authorityFade = 0.0f;
    lock.trimRevision = trimCaptureGetRevision();

    for (int i = 0; i < 3; i++) {
        lock.errorRad[i] = 0.0f;
        lock.authority[i] = 0.0f;
        lock.authorityFrom[i] = 0.0f;
        lock.letGo[i] = 0.0f;
        lock.turnRate[i] = 0.0f;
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

static float verticalComponent(const float v[3], const float g[3])
{
    return v[0] * g[0] + v[1] * g[1] + v[2] * g[2];
}

// Express the old error in the new body frame and move the reference by the
// stick-flown share, and all of the commanded rotation, in the same cycle.
// Both increments are normalised below in one operation: the two scalar
// normalisation factors cancel.
static void followRotation(quaternion *error, const float rate[3], const float commanded[3], float dt,
                           const float g[3], float release)
{
    float follow[3];
    for (int i = 0; i < 3; i++) {
        follow[i] = rate[i] * (1.0f - lock.authority[i]) + commanded[i] * lock.authority[i];
    }

    // Leave the vertical part to swing-twist release. Projection can introduce
    // motion on another axis: never follow more than the actual non-heading turn or the
    // commanded one. The commanded one counts too, as it is a smoothed rate: a wobble on top of
    // it swings below it as much as above, and cutting one half off would add up to an error.
    // It counts only as far as the aircraft does turn that way on average: in a banked turn
    // held with elevator the commanded pitch rate alone is not all heading, but the turn is.
    const float heading = release * verticalComponent(rate, g);
    const float stickHeading = release * verticalComponent(follow, g);
    const float commandedHeading = release * verticalComponent(commanded, g);
    for (int i = 0; i < 3; i++) {
        const float motion = rate[i] - heading * g[i];
        lock.turnRate[i] += (motion - lock.turnRate[i]) * dt / (COMMANDED_RATE_TIME + dt);
        const float asked = constrainf(commanded[i] - commandedHeading * g[i],
                                       fminf(0.0f, lock.turnRate[i]), fmaxf(0.0f, lock.turnRate[i]));
        follow[i] = constrainf(follow[i] - stickHeading * g[i], fminf(0.0f, fminf(motion, asked)),
                               fmaxf(0.0f, fmaxf(motion, asked)));
    }

    const float k = DEGREES_TO_RADIANS(0.5f * dt);
    quaternion inverse = { 1, -k * rate[0], -k * rate[1], -k * rate[2] };
    quaternion ref = { 1, k * follow[0], k * follow[1], k * follow[2] };
    quaternion tmp;
    imuQuaternionMultiplication(&inverse, error, &tmp);
    imuQuaternionMultiplication(&tmp, &ref, error);
    quatNormalize(error);
}

static void releaseHeading(quaternion *error, const float g[3], float release)
{
    // Shortest twist of the inverse error about earth vertical in body axes.
    const float z = -(g[0] * error->x + g[1] * error->y + g[2] * error->z);
    if (release <= 0 || sq(error->w) + sq(z) <= sq(DAMPED_LOCK_SMALL_ANGLE)) {
        return;
    }

    const float half = release * atan2f(error->w < 0 ? -z : z, fabsf(error->w));
    const float sine = sinf(half);
    quaternion twist = { cosf(half), sine * g[0], sine * g[1], sine * g[2] };
    quaternion out;
    imuQuaternionMultiplication(&twist, error, &out);
    quatNormalize(&out);
    *error = out;
}

// Lock authority for a stick deflection: 1 inside the deadband, 0 at full stick
STATIC_UNIT_TESTED float dampedLockAuthority(float deflection, float deadband)
{
    const float span = 1.0f - deadband;
    const float x = (span > 0.0f) ? constrainf((fabsf(deflection) - deadband) / span, 0.0f, 1.0f) :
                                    (fabsf(deflection) > deadband ? 1.0f : 0.0f);

    return sq(1.0f - x);
}

void dampedLockUpdate(const float rate[3], const float commanded[3], bool damped, float rollRelease)
{
    const float *g = rMat[2];
    if (!rate || !lock.enabled || lock.strength <= 0 || !isAttitudeEstimateReady() ||
        !isfinitef(g[0]) || !isfinitef(g[1]) || !isfinitef(g[2])) {
        if (lock.holding) {
            dampedLockReset();
        }
        return;
    }

    const float dt = pidGetDT();
    const bool valid = dt > 0 && dt <= 0.1f && isfinitef(dt) &&
                       isfinitef(rate[0]) && isfinitef(rate[1]) && isfinitef(rate[2]);
    const float target = damped ? 1.0f : 0.0f;
    const bool airborne = isAirborne();
    lock.effective = lock.strength * (airborne ? 1.0f : DAMPED_LOCK_GROUND_SCALE);
    if (!lock.holding) {
        lock.modeWeight = target;
    } else if (valid) {
        const float step = dt / DAMPED_LOCK_FADE_TIME;
        lock.modeWeight += constrainf(target - lock.modeWeight, -step, step);
    }

    // A trim capture removes the radio trim from getDeflection(), restoring the lock's stick
    // authority on that axis. Fade authority across the change so the correction cannot step.
    if (trimCaptureGetRevision() != lock.trimRevision) {
        lock.trimRevision = trimCaptureGetRevision();
        for (int i = 0; i < 3; i++) {
            lock.authorityFrom[i] = lock.authority[i];
        }
        lock.authorityFade = 0.0f;
        lock.authorityFading = true;
    }

    for (int i = 0; i < 3; i++) {
        const float weight = lock.modeWeight * (i == FD_ROLL ? 1.0f - rollRelease : 1.0f);
        const float newAuthority = dampedLockAuthority(getDeflection(i), lock.deadband) * weight;
        lock.authority[i] = lock.authorityFading
            ? lock.authorityFrom[i] + (newAuthority - lock.authorityFrom[i]) * lock.authorityFade
            : newAuthority;
    }
    if (lock.authorityFading && valid) {
        lock.authorityFade = fminf(1.0f, lock.authorityFade + dt / DAMPED_LOCK_FADE_TIME);
        if (lock.authorityFade >= 1.0f) {
            lock.authorityFading = false;
        }
    }

    // Capture with zero error, even if the aircraft is already rotating.
    if (!lock.holding) {
        lock.holding = true;
        for (int i = 0; i < 3; i++) {
            lock.flags[i] = (airborne ? 0 : DAMPED_LOCK_FLAG_GROUND) |
                            (pidAxisSaturated(i) ? DAMPED_LOCK_FLAG_SATURATED : 0);
        }
        return;
    }

    const float release = constrainf((DAMPED_LOCK_HEADING_NONE - fabsf(g[0])) /
                                     (DAMPED_LOCK_HEADING_NONE - DAMPED_LOCK_HEADING_FULL), 0.0f, 1.0f);
    quaternion qError;
    dampedLockRotationVectorToQuat(lock.errorRad, &qError);
    if (valid) {
        followRotation(&qError, rate, commanded, dt, g, release);
    }
    releaseHeading(&qError, g, release);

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
        if (valid) {
            e[i] *= 1.0f - MIN(lock.letGo[i] * dt, 1.0f);
        }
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

    for (int i = 0; i < 3; i++) {
        lock.errorRad[i] = e[i];
        lock.surface[i] = lock.effective * lock.authority[i] * DAMPED_LOCK_CAP_MAX *
                          tanhf(DAMPED_LOCK_GAIN_MAX * RADIANS_TO_DEGREES(e[i]) / DAMPED_LOCK_CAP_MAX);
    }
}

// Same signed body axes and surface units as Wingflight axisP.
void dampedLockGetLog(dampedLockLog_t *log)
{
    log->flags = lock.holding ? BIT(5) : 0;
    log->strength = lrintf(lock.effective * 1000);
    for (int i = 0; i < 3; i++) {
        log->surface[i] = lrintf(lock.surface[i] * 1000);
        log->error[i] = lrintf(RADIANS_TO_DEGREES(lock.errorRad[i]) * 10);
        log->authority[i] = lrintf(lock.authority[i] * 1000);
        log->letGo[i] = lrintf(lock.letGo[i] * 100);
        if (lock.flags[i] & DAMPED_LOCK_FLAG_CLAMPED) log->flags |= BIT(0);
        if (lock.flags[i] & DAMPED_LOCK_FLAG_SATURATED) log->flags |= BIT(1 + i);
        if (lock.flags[i] & DAMPED_LOCK_FLAG_GROUND) log->flags |= BIT(4);
    }
}

float dampedLockApply(int axis)
{
    DEBUG_AXIS(DAMPED_LOCK, axis, 0, lrintf(lock.surface[axis] * 1000.0f));
    DEBUG_AXIS(DAMPED_LOCK, axis, 1, lrintf(constrainf(RADIANS_TO_DEGREES(lock.errorRad[axis]) * 10.0f, -32767.0f, 32767.0f)));
    DEBUG_AXIS(DAMPED_LOCK, axis, 2, lrintf(lock.authority[axis] * 1000.0f));
    DEBUG_AXIS(DAMPED_LOCK, axis, 3, lrintf(lock.letGo[axis] * 100.0f));
    DEBUG_AXIS(DAMPED_LOCK, axis, 4, lock.flags[axis]);
    DEBUG_AXIS(DAMPED_LOCK, axis, 5, lrintf(lock.effective * 100.0f));

    return lock.surface[axis];
}

#endif
