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
float rMat[3][3];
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

uint32_t mockTrimRevision = 0;
uint32_t trimCaptureGetRevision(void) { return mockTrimRevision; }
}

// The correction at damped_lock = 100, as damped_lock.c defines it
static const float GAIN = 0.0028f;  // surface travel per degree
static const float CAP = 0.021f;

static float expectedSurface(float strength, float errorDeg)
{
    return strength * CAP * tanhf(GAIN * errorDeg / CAP);
}

class DampedLockTest : public ::testing::Test {
  public:
    void SetUp() override {
        pgResetAll();
        dampedLockReleaseKnob();
        qEst = { 1, 0, 0, 0 };
        memset(stick, 0, sizeof(stick));
        memset(saturated, 0, sizeof(saturated));
        mockTrimRevision = 0;
        airborne = true;
        attitudeReady = true;
        loopDT = 0.001f;
        damped = true;

        config = *dampedLockConfigs(0);
        config.strength = 100;
        init();
    }

    void TearDown() override {
        dampedLockSetState(false);
    }

    // Capture at the current attitude before injecting motion.
    void init(void) {
        memset(rates, 0, sizeof(rates));
        dampedLockInit(&config);
        dampedLockSetState(false);
        dampedLockSetState(true);
        float out[3];
        step(out);
    }

    // Rotate the estimate about the earth vertical (a heading change), degrees
    void turn(float yawDeg) {
        for (int i = 0; i < 3; i++) {
            rates[i] = rMat[2][i] * yawDeg / loopDT;
        }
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
        const float xyz[] = { dq.x, dq.y, dq.z };
        // Invert the normalised first-order gyro increment for a finite test rotation.
        for (int i = 0; i < 3; i++) {
            rates[i] = RADIANS_TO_DEGREES(2 * xyz[i] / (dq.w * loopDT));
        }
        imuQuaternionMultiplication(&qEst, &dq, &out);
        qEst = out;
    }

    // One PID loop. Update the estimated vertical independently of the gyro.
    void step(float out[3]) {
        const quaternion q = qEst;
        rMat[2][0] = 2 * (q.x*q.z - q.w*q.y);
        rMat[2][1] = 2 * (q.y*q.z + q.w*q.x);
        rMat[2][2] = 1 - 2 * (q.x*q.x + q.y*q.y);
        dampedLockUpdate(rates, commanded, damped, release);
        for (int i = 0; i < 3; i++) {
            rates[i] = 0;
            out[i] = dampedLockApply(i);
        }
    }

    // Hold the current attitude for a number of PID cycles.
    void hold(int cycles, float out[3]) {
        for (int i = 0; i < cycles; i++) {
            step(out);
        }
    }

    dampedLockConfig_t config;
    bool damped;
    float rates[3] = {};
    float commanded[3] = {};    // the part of rates the stick explains
    float release = 0;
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
    EXPECT_EQ(defaults->strength, 50);     // as a lock knob at centre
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
    for (const float dt : { 0.003f, 0.001f, 0.000125f }) {
        loopDT = dt;
        init();
        float out[3];
        for (int i = 0; i < 10; i++) {
            rates[0] = 0.5f / dt;
            step(out);
        }
        const float initial = atanhf(out[0] / CAP) * CAP / GAIN;
        const float expected = dt == 0.003f ? -4.972551f : dt == 0.001f ? -4.990811f : -4.998823f;
        EXPECT_NEAR(initial, expected, 0.001f);
        const int cycles = lrintf(3 / dt);
        hold(cycles, out);
        const float finalError = atanhf(out[0] / CAP) * CAP / GAIN;
        EXPECT_NEAR(finalError / initial, pow(1.0 - dt / 3.0, cycles), 0.000368);
    }
}

TEST_F(DampedLockTest, OnlyOvershootRemainsAfterRollingRelease)
{
    float rate = 0;
    float out[3];
    for (int i = 0; i <= 3200; i++) {
        stick[0] = i < 100 ? i * 0.01f : i < 1100 ? 1 : i < 1200 ? (1200 - i) * 0.01f : 0;
        rate += (200 * stick[0] - rate) * 0.01f;
        rates[0] = rate;
        step(out);
        if (i == 1000) { EXPECT_FLOAT_EQ(out[0], 0); }
        if (i == 1150) { EXPECT_NEAR(out[0], -0.000646f, 0.00002f); }
        if (i == 1200) { EXPECT_NEAR(out[0], -0.012978f, 0.00002f); }
        if (i == 1500) { EXPECT_NEAR(out[0], -0.0204028f, 0.00002f); }
        if (i == 3200) { EXPECT_NEAR(out[0], -0.017815f, 0.00002f); }
    }
}

TEST_F(DampedLockTest, LiveProfileRetainsErrorUntilStrengthIsZero)
{
    float out[3];
    rotate(5, 0, 0);
    step(out);
    const float before = out[0];
    config.strength = 50;
    dampedLockInit(&config);
    step(out);
    EXPECT_NEAR(out[0], before / 2, 1e-4f);
    dampedLockSetKnob(988);
    step(out);
    EXPECT_FLOAT_EQ(out[0], 0);
    dampedLockReleaseKnob();
    rates[0] = 50;
    step(out);
    EXPECT_FLOAT_EQ(out[0], 0);
}

TEST_F(DampedLockTest, KnifeEdgeReleasesPitchAndKeepsYaw)
{
    rotate(90, 0, 0);
    init();
    float out[3];
    rates[1] = 1000;
    step(out);
    EXPECT_NEAR(out[1], 0, 1e-6f);
    rates[2] = 1000;
    step(out);
    EXPECT_NEAR(out[2], -0.0027824f, 0.000002f);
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
    EXPECT_LT(out[FD_PITCH], -0.007f);
}

// A trim capture removes the radio trim from getDeflection(), restoring the lock's stick
// authority on that axis. Fade authority across the change so the correction cannot step.
TEST_F(DampedLockTest, AuthorityFadesAcrossATrimCapture)
{
    dampedLockLog_t log;
    float out[3];

    // The radio trim holds the lock off on roll
    stick[FD_ROLL] = 1.0f;
    step(out);
    dampedLockGetLog(&log);
    EXPECT_EQ(0, log.authority[FD_ROLL]);

    // The capture centres the stick in one go: authority returns over 0.3 s, not in one step
    stick[FD_ROLL] = 0.0f;
    mockTrimRevision++;
    step(out);
    dampedLockGetLog(&log);
    EXPECT_EQ(0, log.authority[FD_ROLL]);
    EXPECT_EQ(1000, log.authority[FD_PITCH]);

    hold(149, out);
    dampedLockGetLog(&log);
    EXPECT_NEAR(0.5f, log.authority[FD_ROLL] / 1000.0f, 0.01f);

    hold(160, out);
    dampedLockGetLog(&log);
    EXPECT_EQ(1000, log.authority[FD_ROLL]);

    // Without a capture the same stick change is immediate
    stick[FD_ROLL] = 1.0f;
    step(out);
    stick[FD_ROLL] = 0.0f;
    step(out);
    dampedLockGetLog(&log);
    EXPECT_EQ(1000, log.authority[FD_ROLL]);
}

// Rotation the stick explains builds no error at any stick position; the rest still does
TEST_F(DampedLockTest, CommandedRotationBuildsNoError)
{
    float out[3];
    stick[FD_ROLL] = 0.2f;
    for (int i = 0; i < 1000; i++) {
        rates[0] = commanded[0] = 60;
        step(out);
        EXPECT_NEAR(out[0], 0, 1e-5f);
    }

    // Faster than commanded: only the excess, the same as that rate with nothing commanded
    for (int i = 0; i < 300; i++) { rates[0] = 90; step(out); }
    const float excess = out[0];
    EXPECT_LT(excess, -0.005f);
    init();
    commanded[0] = 0;
    for (int i = 0; i < 300; i++) { rates[0] = 30; step(out); }
    EXPECT_NEAR(out[0], excess, 1e-4f);
}

// The commanded rate is the smoothed rotation, so a wobble on top of it swings below it as much as
// above: it must average out, not add up to an error against the stick
TEST_F(DampedLockTest, WobbleOnCommandedRotationDoesNotAddUp)
{
    float out[3];
    stick[FD_ROLL] = 0.1f;
    double sum = 0;
    for (int i = 0; i < 8000; i++) {
        rates[0] = 40 + 60 * sinf(2 * M_PIf * 2 * i * 0.001f);
        // As updateCommandedRate() in pid.c, with a rate limit above the mean
        commanded[0] = constrainf(commanded[0] + (rates[0] - commanded[0]) * loopDT / (0.2f + loopDT), 0, 80);
        step(out);
        if (i >= 4000) sum += out[0];
    }
    EXPECT_NEAR(sum / 4000, 0, 0.005);
}

// A banked turn held with elevator is all heading. The commanded pitch rate alone is not, and
// must not move the held attitude
TEST_F(DampedLockTest, CommandedPitchInBankedTurnBuildsNoError)
{
    for (float bank : { 45.0f, 60.0f }) {
        float out[3];
        stick[FD_PITCH] = 0;
        commanded[1] = 0;
        qEst = { 1, 0, 0, 0 };
        rotate(bank, 0, 0);
        init();
        stick[FD_PITCH] = 0.15f;
        const float turnRate = 9.81f / 20 * tanf(DEGREES_TO_RADIANS(bank)) * RADIANS_TO_DEGREES(1.0f);
        for (int i = 0; i < 10000; i++) {
            turn(turnRate * loopDT);
            commanded[1] = 0.8f * rates[1];
            step(out);
            for (float surface : out) ASSERT_NEAR(surface, 0, 1e-3f) << bank << " " << i;
        }
    }
}

// Where another loop closes the axis (leveling, ATT HOLD), pid.c passes weight 0
TEST_F(DampedLockTest, StepsAsideAtWeightZero)
{
    damped = false;
    float out[3];
    step(out);
    rotate(10, 10, 10);
    hold(3000, out);
    for (int i = 0; i < 3; i++) {
        EXPECT_FLOAT_EQ(out[i], 0.0f);
    }

    damped = true;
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
    EXPECT_LT(out[FD_PITCH], -0.0035f);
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
    EXPECT_EQ(dampedLockConfigs(0)->strength, 0);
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
        init();
        float out[3];
        for (int i = 0; i < 10; i++) {
            rates[0] = 500;
            step(out);
        }
        if (pitch == 70) {
            EXPECT_NEAR(out[0], -0.0035912f, 0.000002f);
            EXPECT_NEAR(out[2], -0.003726f, 0.000002f);
        } else if (pitch == 85) {
            EXPECT_NEAR(out[0], -0.0122214f, 0.000002f);
        } else {
            EXPECT_LT(out[0], -0.007f);
        }
    }
}

TEST_F(DampedLockTest, EstimateCorrectionsDoNotFlyTheModel)
{
    float out[3];
    rotate(9, 15, 3);
    memset(rates, 0, sizeof(rates));
    step(out);
    for (float u : out) EXPECT_FLOAT_EQ(u, 0);
}

TEST_F(DampedLockTest, RollOnUplineAndPullInBank)
{
    for (int axis : { FD_ROLL, FD_PITCH }) {
        for (float angle : { 10.f, 30.f, 45.f, 60.f, 70.f }) {
            qEst = { 1, 0, 0, 0 };
            rotate(axis == FD_PITCH ? angle : 0, axis == FD_ROLL ? angle : 0, 0);
            init();
            stick[axis] = 1;
            float out[3];
            for (int n = 0; n < (axis == FD_ROLL ? 1800 : 1000); n++) {
                rotate(axis == FD_ROLL ? 0.2f : 0, axis == FD_PITCH ? (angle == 60 ? 0.1f : 0.15f) : 0, 0);
                step(out);
            }
            stick[axis] = 0;
            step(out);
            for (float u : out) EXPECT_NEAR(u, 0, 0.01f) << axis << " at " << angle;
        }
    }
}

TEST_F(DampedLockTest, BankedTurnWithStick)
{
    rotate(45, 0, 0);
    init();
    float out[3];
    for (int axis : { FD_PITCH, FD_YAW }) {
        stick[axis] = 0.5f;
        for (int n = 0; n < 30000; n++) {
            rates[1] = rates[2] = 20 / sqrtf(2);
            step(out);
        }
        stick[axis] = 0;
        step(out);
        for (float u : out) EXPECT_NEAR(u, 0, 1e-4f);
    }
}

TEST_F(DampedLockTest, ShallowTurnWithBiasedVertical)
{
    rotate(0, -6.76f, 0);
    rotate(25.63f, 0, 0);
    init();
    float out[3];
    for (int n = 0; n < 60000; n++) {
        rates[1] = 17.0423f * sinf(DEGREES_TO_RADIANS(20));
        rates[2] = 17.0423f * cosf(DEGREES_TO_RADIANS(20));
        step(out);
    }
    EXPECT_NEAR(out[0], 0.01386f, 0.0002f);
    EXPECT_NEAR(out[1], 0.010703f, 0.0002f);
    EXPECT_NEAR(out[2], -0.007504f, 0.0002f);
}

TEST_F(DampedLockTest, FadeAndHangRelease)
{
    float out[3];
    rotate(5, 0, 0);
    step(out);
    damped = false;
    hold(150, out);
    EXPECT_NEAR(out[0], -0.0049f, 0.002f);
    hold(151, out);
    EXPECT_NEAR(out[0], 0, 1e-6f);
    damped = true;
    hold(301, out);
    release = 1;
    rotate(5, 5, 0);
    step(out);
    EXPECT_FLOAT_EQ(out[0], 0);
    EXPECT_LT(out[1], -0.007f);
}

TEST_F(DampedLockTest, InvalidRateOrTimeSkipsIntegrationAndLeak)
{
    float out[3];
    rotate(5, 0, 0);
    step(out);
    const float value = out[0];
    rates[0] = NAN;
    step(out);
    EXPECT_NEAR(out[0], value, 1e-6f);
    loopDT = 1;
    rates[0] = 500;
    step(out);
    EXPECT_NEAR(out[0], value, 1e-6f);
}

TEST_F(DampedLockTest, KnobOverridesStrengthAcrossProfileChanges)
{
    for (int strength : { 0, 40, 100 }) {
        config.strength = strength;
        dampedLockInit(&config);
        dampedLockSetKnob(988);
        EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 0);
        dampedLockSetKnob(1249);
        EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 25);
        dampedLockSetKnob(1500);
        EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 50);
        dampedLockSetKnob(2012);
        EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 100);
        dampedLockSetKnob(1500);
        dampedLockSetKnob(0);           // invalid pulse: keeps the last position
        EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 50);
    }
    config.strength = 40;
    dampedLockInit(&config);
    EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 50);
    dampedLockReleaseKnob();
    EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 40);
}

TEST_F(DampedLockTest, ReleasedKnobKeepsSteppedAdjustment)
{
    dampedLockSetKnob(1500);
    set_ADJUSTMENT_DAMPED_LOCK(30);
    dampedLockReleaseKnob();
    EXPECT_EQ(get_ADJUSTMENT_DAMPED_LOCK(), 30);
}

TEST_F(DampedLockTest, LogReportsGroundScaleSaturationAndReset)
{
    dampedLockLog_t log;
    float out[3];
    airborne = false;
    saturated[1] = saturated[2] = true;
    rotate(90, 0, 0);
    step(out);
    dampedLockGetLog(&log);
    EXPECT_EQ(log.flags, 1 + 4 + 8 + 16 + 32);
    EXPECT_EQ(log.strength, 250);
    EXPECT_EQ(log.surface[0], -5);
    EXPECT_EQ(log.error[0], -600);
    EXPECT_EQ(log.authority[0], 1000);
    EXPECT_EQ(log.letGo[0], 533);
    dampedLockSetState(false);
    dampedLockGetLog(&log);
    EXPECT_EQ(log.flags, 0);
    EXPECT_EQ(log.surface[0], 0);
    EXPECT_EQ(log.strength, 0);
}
