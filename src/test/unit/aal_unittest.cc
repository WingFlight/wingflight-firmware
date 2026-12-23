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
#include "flight/aal.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "pg/pid.h"

void aalQuatToRotationVector(const quaternion *q, float v[3]);
void aalRotationVectorToQuat(const float v[3], quaternion *q);
float aalAuthority(float deflection, float deadband, float authorityMin);
}

extern "C" {
// Attitude estimate, pilot input and loop state that aal.c reads
static quaternion qEst;
static float setpoint[3];
static float stick[3];
static bool airborne;
static bool attitudeReady;
static bool saturated[3];
static float loopDT;

void getQuaternion(quaternion *q) { *q = qEst; }
bool isAttitudeEstimateReady(void) { return attitudeReady; }
bool isAirborne(void) { return airborne; }
float getSetpoint(int axis) { return setpoint[axis]; }
float getDeflection(int axis) { return stick[axis]; }
float pidGetDT(void) { return loopDT; }
bool mixerSaturated(uint8_t index) { return saturated[index - MIXER_IN_STABILIZED_ROLL]; }

// Hamilton product, written out independently of imu.c's factored form
void imuQuaternionMultiplication(quaternion *a, quaternion *b, quaternion *r)
{
    const quaternion p = *a, q = *b;
    r->w = p.w * q.w - p.x * q.x - p.y * q.y - p.z * q.z;
    r->x = p.w * q.x + p.x * q.w + p.y * q.z - p.z * q.y;
    r->y = p.w * q.y - p.x * q.z + p.y * q.w + p.z * q.x;
    r->z = p.w * q.z + p.x * q.y - p.y * q.x + p.z * q.w;
}

pidProfile_t *currentPidProfile;
uint8_t debugMode;
uint8_t debugAxis;
int32_t debug[DEBUG_VALUE_COUNT];
uint32_t __timing[DEBUG_VALUE_COUNT];
}

static const float GAIN = 4.0f;   // the default aal_gain of 40

class AalTest : public ::testing::Test {
  public:
    void SetUp() override {
        pgResetAll();
        qEst = { 1, 0, 0, 0 };
        memset(setpoint, 0, sizeof(setpoint));
        memset(stick, 0, sizeof(stick));
        memset(saturated, 0, sizeof(saturated));
        airborne = true;
        attitudeReady = true;
        loopDT = 0.001f;

        config = *aalConfigs(0);
        config.capture_time = 0;  // full spring at once unless a test is about the fade-in
        init();
    }

    void TearDown() override {
        aalSetState(false);
    }

    void init(void) {
        aalInit(&config);
        aalSetState(false);
        aalSetState(true);
    }

    // Rotate the estimate by a body-frame rotation vector, degrees
    void rotate(float rollDeg, float pitchDeg, float yawDeg) {
        const float v[3] = { DEGREES_TO_RADIANS(rollDeg), DEGREES_TO_RADIANS(pitchDeg), DEGREES_TO_RADIANS(yawDeg) };
        quaternion dq, out;
        aalRotationVectorToQuat(v, &dq);
        imuQuaternionMultiplication(&qEst, &dq, &out);
        qEst = out;
    }

    // One PID loop: all three axes, roll first. Returns the setpoints out of the lock.
    void step(float out[3]) {
        for (int i = 0; i < 3; i++) {
            out[i] = aalApply(i, setpoint[i]);
        }
    }

    // The IMU's own gyro integration step (imuMahonyAHRSupdate with no accelerometer correction)
    void imuStep(const float rateDeg[3]) {
        const float gx = 0.5f * loopDT * DEGREES_TO_RADIANS(rateDeg[0]);
        const float gy = 0.5f * loopDT * DEGREES_TO_RADIANS(rateDeg[1]);
        const float gz = 0.5f * loopDT * DEGREES_TO_RADIANS(rateDeg[2]);
        const quaternion b = qEst;
        qEst.w += -b.x * gx - b.y * gy - b.z * gz;
        qEst.x +=  b.w * gx + b.y * gz - b.z * gy;
        qEst.y +=  b.w * gy - b.x * gz + b.z * gx;
        qEst.z +=  b.w * gz + b.x * gy - b.y * gx;
        const float n = sqrtf(qEst.w * qEst.w + qEst.x * qEst.x + qEst.y * qEst.y + qEst.z * qEst.z);
        qEst.w /= n; qEst.x /= n; qEst.y /= n; qEst.z /= n;
    }

    // One loop where the aircraft rotates exactly at the commanded rates (a perfect rate loop),
    // as the IMU integrates it
    void stepPerfectPlant(void) {
        float out[3];
        step(out);
        imuStep(out);
    }

    // Attitude error from the estimate to the level reference, degrees
    float errorFromStart(void) {
        quaternion conj = { qEst.w, -qEst.x, -qEst.y, -qEst.z };
        if (conj.w < 0) {
            conj = { -conj.w, -conj.x, -conj.y, -conj.z };
        }
        float v[3];
        aalQuatToRotationVector(&conj, v);
        return RADIANS_TO_DEGREES(sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]));
    }

    aalConfig_t config;
};

TEST_F(AalTest, RotationVectorRoundTrip)
{
    const float v[3] = { 0.3f, -0.7f, 1.1f };
    quaternion q;
    aalRotationVectorToQuat(v, &q);

    float back[3];
    aalQuatToRotationVector(&q, back);
    for (int i = 0; i < 3; i++) {
        EXPECT_NEAR(back[i], v[i], 1e-3f);
    }

    const float zero[3] = { 0, 0, 0 };
    aalRotationVectorToQuat(zero, &q);
    EXPECT_FLOAT_EQ(q.w, 1.0f);
    aalQuatToRotationVector(&q, back);
    EXPECT_FLOAT_EQ(back[0], 0.0f);
}

TEST_F(AalTest, AuthorityCurve)
{
    EXPECT_FLOAT_EQ(aalAuthority(0.0f, 0.05f, 0.0f), 1.0f);
    EXPECT_FLOAT_EQ(aalAuthority(0.05f, 0.05f, 0.0f), 1.0f);    // edge of the deadband
    EXPECT_FLOAT_EQ(aalAuthority(-1.0f, 0.05f, 0.0f), 0.0f);    // full stick, either way
    EXPECT_FLOAT_EQ(aalAuthority(1.0f, 0.05f, 0.3f), 0.3f);     // authority_min kept
    EXPECT_NEAR(aalAuthority(0.525f, 0.05f, 0.0f), 0.25f, 1e-4f); // halfway: (1 - 0.5)^2
    EXPECT_FLOAT_EQ(aalAuthority(0.5f, 1.0f, 0.0f), 1.0f);      // 100 % deadband: always full
}

TEST_F(AalTest, EngagesOnCurrentAttitudeWithoutCorrection)
{
    aalSetState(false);
    rotate(40, -20, 90);
    aalSetState(true);

    float out[3];
    step(out);
    for (int i = 0; i < 3; i++) {
        EXPECT_NEAR(out[i], 0.0f, 1e-3f);
    }
}

TEST_F(AalTest, InactivePassesSetpointThrough)
{
    aalSetState(false);
    rotate(20, 0, 0);

    EXPECT_FLOAT_EQ(aalApply(FD_ROLL, 123.0f), 123.0f);
    EXPECT_FALSE(aalIsActive());
}

// Positive body roll needs negative roll rate to come back: the correction opposes the
// disturbance on each axis, at gain deg/s per degree
TEST_F(AalTest, CorrectionOpposesDisturbancePerAxis)
{
    for (int axis = 0; axis < 3; axis++) {
        qEst = { 1, 0, 0, 0 };
        init();

        float d[3] = { 0, 0, 0 };
        d[axis] = 10.0f;
        rotate(d[0], d[1], d[2]);

        float out[3];
        step(out);
        EXPECT_NEAR(out[axis], -10.0f * GAIN, 0.2f) << "axis " << axis;
        for (int other = 0; other < 3; other++) {
            if (other != axis) {
                EXPECT_NEAR(out[other], 0.0f, 0.2f) << "axis " << axis << " other " << other;
            }
        }
    }
}

TEST_F(AalTest, ClosedLoopReturnsToReferenceFromCombinedDisturbance)
{
    rotate(15, -10, 20);

    for (int i = 0; i < 3000; i++) {
        stepPerfectPlant();
    }

    EXPECT_LT(errorFromStart(), 0.1f);
}

// The aircraft follows the stick exactly: the reference moves with it, so nothing is corrected
TEST_F(AalTest, ReferenceFollowsTrackedCommand)
{
    setpoint[FD_ROLL] = 200.0f;
    setpoint[FD_PITCH] = -50.0f;
    stick[FD_ROLL] = 0.6f;
    stick[FD_PITCH] = 0.2f;

    float out[3];
    for (int i = 0; i < 2000; i++) {
        step(out);
        imuStep(setpoint);
    }

    for (int i = 0; i < 3; i++) {
        EXPECT_NEAR(out[i], setpoint[i], 0.5f) << "axis " << i;
    }
}

// Stick released after a rotation the aircraft followed: the lock holds where it stopped. The
// plant here moves one loop after the reference, so at most that one loop of rotation (0.18
// degrees) is left between them, not the 180 degrees the stick commanded.
TEST_F(AalTest, NoSnapBackAfterRelease)
{
    setpoint[FD_ROLL] = 180.0f;
    stick[FD_ROLL] = 0.5f;
    for (int i = 0; i < 1000; i++) {   // 180 degrees
        stepPerfectPlant();
    }

    setpoint[FD_ROLL] = 0;
    stick[FD_ROLL] = 0;
    float out[3];
    step(out);
    EXPECT_LE(fabsf(out[FD_ROLL]), GAIN * 180.0f * loopDT * 1.05f);
}

TEST_F(AalTest, StoredErrorIsBounded)
{
    config.max_error = 30;
    init();
    rotate(60, 0, 0);

    float out[3];
    step(out);
    EXPECT_NEAR(out[FD_ROLL], -30.0f * GAIN, 0.5f);

    // The bound moved the reference: the aircraft coming back 30 degrees is all it takes
    rotate(-30, 0, 0);
    step(out);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 0.5f);
}

TEST_F(AalTest, NearHalfTurnErrorStaysFinite)
{
    for (float deg : { 179.0f, 180.0f, 181.0f }) {
        qEst = { 1, 0, 0, 0 };
        init();
        rotate(0, deg, 0);

        float out[3];
        step(out);
        for (int i = 0; i < 3; i++) {
            EXPECT_TRUE(isfinite(out[i]));
        }
        EXPECT_LE(fabsf(out[FD_PITCH]), config.max_error * GAIN + 0.5f);
    }
}

TEST_F(AalTest, CorrectionMagnitudeClampedKeepingDirection)
{
    config.max_rate = 50;
    init();
    rotate(20, 20, 0);

    float out[3];
    step(out);
    EXPECT_NEAR(sqrtf(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]), 50.0f, 0.5f);
    EXPECT_NEAR(out[FD_ROLL], out[FD_PITCH], 0.5f);
}

// Full stick: no spring on that axis, and the stored error relaxes away so nothing comes back
TEST_F(AalTest, FullStickRelaxesThatAxisOnly)
{
    rotate(10, 10, 0);
    stick[FD_ROLL] = 1.0f;

    float out[3];
    step(out);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 1e-3f);
    EXPECT_LT(out[FD_PITCH], -30.0f);

    for (int i = 0; i < 2000; i++) {   // 10 relax time constants
        step(out);
    }

    stick[FD_ROLL] = 0;
    step(out);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 0.1f);
    EXPECT_NEAR(out[FD_PITCH], -10.0f * GAIN, 1.0f);
}

TEST_F(AalTest, OnGroundWeakSpringAndNoBuildUp)
{
    airborne = false;
    rotate(10, 0, 0);

    float out[3];
    step(out);
    EXPECT_NEAR(out[FD_ROLL], -10.0f * GAIN * 0.25f, 0.3f);

    for (int i = 0; i < 2000; i++) {
        step(out);
    }
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 0.1f);
}

TEST_F(AalTest, SaturationRelaxesStoredError)
{
    rotate(10, 0, 0);
    saturated[FD_ROLL] = true;

    float out[3];
    for (int i = 0; i < 2000; i++) {
        step(out);
    }

    saturated[FD_ROLL] = false;
    step(out);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 0.1f);
}

TEST_F(AalTest, SpringFadesInOverCaptureTime)
{
    config.capture_time = 100;   // ms
    init();
    rotate(10, 0, 0);

    float out[3];
    step(out);
    EXPECT_NEAR(out[FD_ROLL], -10.0f * GAIN * 0.01f, 0.05f);

    for (int i = 0; i < 99; i++) {
        step(out);
    }
    EXPECT_NEAR(out[FD_ROLL], -10.0f * GAIN, 0.2f);
}

TEST_F(AalTest, ReengageDiscardsOldReference)
{
    rotate(30, 0, 0);
    aalSetState(false);
    aalSetState(true);

    float out[3];
    step(out);
    EXPECT_NEAR(out[FD_ROLL], 0.0f, 1e-3f);
}

TEST_F(AalTest, NoAttitudeEstimateMeansNoCorrection)
{
    attitudeReady = false;
    rotate(30, 0, 0);

    float out[3];
    step(out);
    EXPECT_FLOAT_EQ(out[FD_ROLL], 0.0f);
}

