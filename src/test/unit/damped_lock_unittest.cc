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

#include <math.h>
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
#include "build/debug.h"
#include "common/axis.h"
#include "common/maths.h"
#include "flight/damped_lock.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "pg/pid.h"

void dampedLockQuatToRotationVector(const quaternion *q, float v[3]);
void dampedLockRotationVectorToQuat(const float v[3], quaternion *q);
float dampedLockAuthority(float deflection, float deadband);
void dampedLockFollowHeading(const quaternion *qEst, quaternion *qRef);
}

extern "C" {
// Attitude estimate, pilot input and loop state that damped_lock.c reads
static quaternion qEst;
static float stick[3];
static bool airborne;
static bool attitudeReady;
static bool saturated[3];
static float loopDT;

void getQuaternion(quaternion *q) { *q = qEst; }
bool isAttitudeEstimateReady(void) { return attitudeReady; }
bool isAirborne(void) { return airborne; }
float getDeflection(int axis) { return stick[axis]; }
float pidGetDT(void) { return loopDT; }
bool mixerSaturated(uint8_t index) { return saturated[index - MIXER_IN_STABILIZED_ROLL]; }
uint8_t getCurrentPidProfileIndex(void) { return 0; }

// Hamilton product, written out independently of imu.c's factored form
void imuQuaternionMultiplication(quaternion *a, quaternion *b, quaternion *r)
{
    const quaternion p = *a, q = *b;
    r->w = p.w * q.w - p.x * q.x - p.y * q.y - p.z * q.z;
    r->x = p.w * q.x + p.x * q.w + p.y * q.z - p.z * q.y;
    r->y = p.w * q.y - p.x * q.z + p.y * q.w + p.z * q.x;
    r->z = p.w * q.z + p.x * q.y - p.y * q.x + p.z * q.w;
}

int get_ADJUSTMENT_DAMPED_LOCK(void);
void set_ADJUSTMENT_DAMPED_LOCK(int value);

pidProfile_t *currentPidProfile;
uint8_t debugMode;
uint8_t debugAxis;
int32_t debug[DEBUG_VALUE_COUNT];
uint32_t __timing[DEBUG_VALUE_COUNT];
}

// The correction at damped_lock = 100, as damped_lock.c defines it
static const float GAIN = 0.04f;   // surface travel per degree
static const float CAP = 0.30f;

static float expectedSurface(float strength, float errorDeg)
{
    return strength * CAP * tanhf(GAIN * errorDeg / CAP);
}

class DampedLockTest : public ::testing::Test {
  public:
    void SetUp() override {
        pgResetAll();
        qEst = { 1, 0, 0, 0 };
        memset(stick, 0, sizeof(stick));
        memset(saturated, 0, sizeof(saturated));
        airborne = true;
        attitudeReady = true;
        loopDT = 0.001f;
        weight = 1.0f;

        config = *dampedLockConfigs(0);
        config.strength = 100;
        init();
    }

    void TearDown() override {
        dampedLockSetState(false);
    }

    // Start over on the current attitude, with one loop run so each axis has its weight
    void init(void) {
        dampedLockInit(&config);
        dampedLockSetState(false);
        dampedLockSetState(true);
        float out[3];
        step(out);
    }

    // Rotate the estimate about the earth vertical (a heading change), degrees
    void turn(float yawDeg) {
        const float v[3] = { 0, 0, DEGREES_TO_RADIANS(yawDeg) };
        quaternion dq, out;
        dampedLockRotationVectorToQuat(v, &dq);
        imuQuaternionMultiplication(&dq, &qEst, &out);
        qEst = out;
    }

    // Rotate the estimate by a body-frame rotation vector, degrees
    void rotate(float rollDeg, float pitchDeg, float yawDeg) {
        const float v[3] = { DEGREES_TO_RADIANS(rollDeg), DEGREES_TO_RADIANS(pitchDeg), DEGREES_TO_RADIANS(yawDeg) };
        quaternion dq, out;
        dampedLockRotationVectorToQuat(v, &dq);
        imuQuaternionMultiplication(&qEst, &dq, &out);
        qEst = out;
    }

    // One PID loop: all three axes, roll first. Returns the surface corrections.
    void step(float out[3]) {
        for (int i = 0; i < 3; i++) {
            out[i] = dampedLockApply(i, weight);
        }
    }

    // Run ms loops with the attitude fixed; returns the last corrections
    void hold(int ms, float out[3]) {
        for (int i = 0; i < ms; i++) {
            step(out);
        }
    }

    dampedLockConfig_t config;
    float weight;
};

TEST_F(DampedLockTest, RotationVectorRoundTrip)
{
    const float v[3] = { 0.3f, -0.7f, 1.1f };
    quaternion q;
    dampedLockRotationVectorToQuat(v, &q);

    float back[3];
    dampedLockQuatToRotationVector(&q, back);
    for (int i = 0; i < 3; i++) {
        EXPECT_NEAR(back[i], v[i], 1e-3f);
    }

    const float zero[3] = { 0, 0, 0 };
    dampedLockRotationVectorToQuat(zero, &q);
    EXPECT_FLOAT_EQ(q.w, 1.0f);
    dampedLockQuatToRotationVector(&q, back);
    EXPECT_FLOAT_EQ(back[0], 0.0f);
}

TEST_F(DampedLockTest, AuthorityCurve)
{
    EXPECT_FLOAT_EQ(dampedLockAuthority(0.0f, 0.05f), 1.0f);
    EXPECT_FLOAT_EQ(dampedLockAuthority(0.05f, 0.05f), 1.0f);      // edge of the deadband
    EXPECT_FLOAT_EQ(dampedLockAuthority(-1.0f, 0.05f), 0.0f);      // full stick, either way
    EXPECT_NEAR(dampedLockAuthority(0.525f, 0.05f), 0.25f, 1e-4f); // halfway: (1 - 0.5)^2
}

TEST_F(DampedLockTest, Defaults)
{
    pgResetAll();
    const dampedLockConfig_t *defaults = dampedLockConfigs(0);
    EXPECT_EQ(defaults->strength, 0);      // off: plain DAMPED
    EXPECT_EQ(defaults->leak_time, 30);
    EXPECT_EQ(defaults->deadband, 5);
    EXPECT_EQ(defaults->relax_time, 20);
}

TEST_F(DampedLockTest, CapturesWithoutCorrection)
{
    dampedLockSetState(false);
    rotate(40, -20, 90);
    dampedLockSetState(true);

    float out[3];
    step(out);
    for (int i = 0; i < 3; i++) {
        EXPECT_NEAR(out[i], 0.0f, 1e-4f);
    }
}

// Each axis: a positive disturbance gives a negative correction, as a gyro damper would. Yaw is
// checked in knife-edge, where a body yaw disturbance is not a heading change.
TEST_F(DampedLockTest, OpposesDisturbanceOnEachAxis)
{
    for (int axis = 0; axis < 3; axis++) {
        qEst = { 1, 0, 0, 0 };
        if (axis == FD_YAW) {
            rotate(90, 0, 0);
        }
        init();
        float d[3] = { 0, 0, 0 };
        d[axis] = 5.0f;
        rotate(d[0], d[1], d[2]);

        float out[3];
        step(out);
        EXPECT_NEAR(out[axis], expectedSurface(1.0f, -5.0f), 2e-3f) << "axis " << axis;
        for (int other = 0; other < 3; other++) {
            if (other != axis) {
                EXPECT_NEAR(out[other], 0.0f, 1e-4f) << "axis " << axis << " other " << other;
            }
        }
    }
}

TEST_F(DampedLockTest, OffGivesNothing)
{
    config.strength = 0;
    init();
    rotate(10, 10, 10);
    float out[3];
    hold(10, out);
    for (int i = 0; i < 3; i++) {
        EXPECT_FLOAT_EQ(out[i], 0.0f);
    }

    // Disabled (stabilisation bypassed): nothing either
    config.strength = 100;
    init();
    dampedLockSetState(false);
    rotate(10, 0, 0);
    step(out);
    EXPECT_FLOAT_EQ(out[FD_ROLL], 0.0f);
}

TEST_F(DampedLockTest, StrengthScalesGainAndCap)
{
    rotate(5, 0, 0);
    float full[3];
    step(full);

    config.strength = 50;
    init();
    rotate(5, 0, 0);
    float half[3];
    step(half);
    EXPECT_NEAR(half[FD_ROLL], full[FD_ROLL] * 0.5f, 1e-5f);

    // Large errors ease into the cap, which scales with the strength too
    init();
    rotate(45, 0, 0);
    step(half);
    EXPECT_LT(fabsf(half[FD_ROLL]), CAP * 0.5f + 1e-5f);
    EXPECT_GT(fabsf(half[FD_ROLL]), CAP * 0.5f * 0.99f);
}

// A gust is resisted, a steady offset (an out-of-trim surface) is let go so the radio trim
// stays in charge and the correction fades to zero
TEST_F(DampedLockTest, LeakLetsSteadyOffsetGo)
{
    rotate(5, 0, 0);
    float out[3];
    step(out);
    const float initial = out[FD_ROLL];
    EXPECT_LT(initial, 0.0f);

    hold(300, out);
    EXPECT_LT(out[FD_ROLL], initial * 0.85f);     // still resisting after 0.3 s

    hold(15000, out);                             // 5 leak times
    EXPECT_GT(out[FD_ROLL], initial * 0.01f);
    EXPECT_LE(out[FD_ROLL], 0.0f);
}

TEST_F(DampedLockTest, LeakTimeSetsLetGo)
{
    config.leak_time = 10;   // 1 s
    init();
    rotate(5, 0, 0);
    float out[3];
    step(out);
    const float initial = out[FD_ROLL];
    hold(1000, out);
    // e^-1 of the error left
    EXPECT_NEAR(out[FD_ROLL], expectedSurface(1.0f, -5.0f * expf(-1.001f)), 1e-3f);
    (void)initial;
}

// The let-go is a rate, so the decay doesn't depend on the loop rate (the quaternion round
// trip each loop adds no gain of its own)
TEST_F(DampedLockTest, LeakIndependentOfLoopRate)
{
    float result[2];
    const float dts[2] = { 0.000125f, 0.002f };
    for (int n = 0; n < 2; n++) {
        loopDT = dts[n];
        init();
        rotate(5, 0, 0);
        float out[3];
        hold(lrintf(3.0f / loopDT), out);
        result[n] = out[FD_ROLL];
    }
    // 3 s at the default 3 s leak time: e^-1
    EXPECT_NEAR(result[0], expectedSurface(1.0f, -5.0f * expf(-1.0f)), 2e-3f);
    EXPECT_NEAR(result[1], result[0], 2e-3f);
}

// The stick flies the axis: no correction, and the held attitude follows the aircraft so the
// lock doesn't pull back when the stick is released
TEST_F(DampedLockTest, StickTakesOver)
{
    float out[3];
    stick[FD_ROLL] = 1.0f;
    rotate(30, 0, 0);
    hold(3000, out);
    EXPECT_FLOAT_EQ(out[FD_ROLL], 0.0f);

    stick[FD_ROLL] = 0.0f;
    step(out);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 1e-3f);

    // The other axes kept their lock
    rotate(0, 5, 0);
    step(out);
    EXPECT_LT(out[FD_PITCH], -0.1f);
}

// Where another loop closes the axis (RATE, leveling, ATT HOLD), pid.c passes weight 0
TEST_F(DampedLockTest, StepsAsideAtWeightZero)
{
    weight = 0.0f;
    float out[3];
    step(out);
    rotate(10, 10, 10);
    hold(3000, out);
    for (int i = 0; i < 3; i++) {
        EXPECT_FLOAT_EQ(out[i], 0.0f);
    }

    weight = 1.0f;
    hold(2, out);
    for (int i = 0; i < 3; i++) {
        EXPECT_NEAR(out[i], 0.0f, 1e-3f);
    }
}

TEST_F(DampedLockTest, GroundIsQuarterStrengthAndRelaxes)
{
    rotate(5, 0, 0);
    float air[3];
    step(air);

    init();
    airborne = false;
    rotate(5, 0, 0);
    float ground[3];
    step(ground);
    EXPECT_LT(ground[FD_ROLL], 0.0f);
    EXPECT_NEAR(ground[FD_ROLL], air[FD_ROLL] * 0.25f, fabsf(air[FD_ROLL]) * 0.02f);

    hold(3000, ground);
    EXPECT_NEAR(ground[FD_ROLL], 0.0f, 1e-4f);
}

TEST_F(DampedLockTest, SaturationRelaxes)
{
    saturated[FD_ROLL] = true;
    rotate(5, 5, 0);
    float out[3];
    hold(3000, out);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 1e-4f);
    EXPECT_LT(out[FD_PITCH], -0.05f);
}

TEST_F(DampedLockTest, StoredErrorIsBounded)
{
    rotate(120, 0, 0);
    float out[3];
    step(out);
    EXPECT_LT(out[FD_ROLL], -CAP * 0.99f);

    // Back by 120: only the bounded 60 degrees were kept, so the lock now pushes the other way
    rotate(-120, 0, 0);
    step(out);
    EXPECT_GT(out[FD_ROLL], CAP * 0.99f);
}

// Inverted, the same body-frame disturbance gives the same body-frame correction
TEST_F(DampedLockTest, WorksInverted)
{
    dampedLockSetState(false);
    rotate(180, 0, 0);
    init();
    rotate(0, 5, 0);
    float out[3];
    step(out);
    EXPECT_NEAR(out[FD_PITCH], expectedSurface(1.0f, -5.0f), 2e-3f);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 1e-4f);
    EXPECT_NEAR(out[FD_YAW], 0.0f, 1e-4f);
}

TEST_F(DampedLockTest, NoEstimateGivesNothing)
{
    attitudeReady = false;
    rotate(10, 0, 0);
    float out[3];
    step(out);
    EXPECT_FLOAT_EQ(out[FD_ROLL], 0.0f);

    // Once ready, it captures the attitude it finds
    attitudeReady = true;
    step(out);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 1e-4f);
}

// Turning the lock up in flight (an adjustment on a knob) starts from the attitude at that moment
TEST_F(DampedLockTest, AdjustmentFromZeroCapturesCurrentAttitude)
{
    config.strength = 0;
    *dampedLockConfigsMutable(0) = config;
    init();
    EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 0);

    rotate(30, 0, 0);
    float out[3];
    hold(10, out);

    set_ADJUSTMENT_DAMPED_LOCK(60);
    EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 60);
    EXPECT_EQ(dampedLockConfigs(0)->strength, 60);
    step(out);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 1e-4f);
    EXPECT_NEAR(out[FD_PITCH], 0.0f, 1e-4f);

    rotate(5, 0, 0);
    step(out);
    EXPECT_NEAR(out[FD_ROLL], expectedSurface(0.6f, -5.0f), 2e-3f);

    set_ADJUSTMENT_DAMPED_LOCK(250);
    EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), DAMPED_LOCK_MAX);
}

// A banked turn with the sticks centred is a heading change: nothing to correct, however long
// the turn, where holding the heading would push rudder and elevator against it
TEST_F(DampedLockTest, CoordinatedTurnNotResisted)
{
    rotate(45, 0, 0);
    init();
    float out[3];
    for (int i = 0; i < 5000; i++) {
        turn(0.02f);   // 20 deg/s
        step(out);
        for (int axis = 0; axis < 3; axis++) {
            ASSERT_NEAR(out[axis], 0.0f, 1e-3f) << "loop " << i << " axis " << axis;
        }
    }

    // Bank and nose angle are still held in the turn
    rotate(5, 0, 0);
    step(out);
    EXPECT_NEAR(out[FD_ROLL], expectedSurface(1.0f, -5.0f), 2e-3f);
}

// Level, a gust that only swings the heading is left to the gyro damping
TEST_F(DampedLockTest, HeadingGustReleased)
{
    rotate(0, 0, 5);
    float out[3];
    step(out);
    for (int axis = 0; axis < 3; axis++) {
        EXPECT_NEAR(out[axis], 0.0f, 1e-4f);
    }
}

// On a vertical line the body roll axis is the earth vertical: roll stays held there
TEST_F(DampedLockTest, VerticalKeepsRoll)
{
    rotate(0, 90, 0);
    init();
    rotate(5, 0, 0);
    float out[3];
    step(out);
    EXPECT_NEAR(out[FD_ROLL], expectedSurface(1.0f, -5.0f), 2e-3f);
}

// The heading release fades between 60 and 80 degrees of nose angle
TEST_F(DampedLockTest, HeadingReleaseFadesNearVertical)
{
    for (float pitch : { 30.0f, 70.0f, 85.0f }) {
        qEst = { 1, 0, 0, 0 };
        rotate(0, pitch, 0);
        quaternion ref = qEst;
        turn(2.0f);
        dampedLockFollowHeading(&qEst, &ref);
        // Heading left between the estimate and the held attitude, degrees
        quaternion refConj = { ref.w, -ref.x, -ref.y, -ref.z };
        quaternion d;
        imuQuaternionMultiplication(&qEst, &refConj, &d);
        const float left = RADIANS_TO_DEGREES(2.0f * atan2f(fabsf(d.z), fabsf(d.w)));
        if (pitch < 60) {
            EXPECT_NEAR(left, 0.0f, 1e-3f);
        } else if (pitch > 80) {
            EXPECT_NEAR(left, 2.0f, 1e-3f);
        } else {
            EXPECT_GT(left, 0.1f);
            EXPECT_LT(left, 1.9f);
        }
    }
}
