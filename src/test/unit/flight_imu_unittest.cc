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

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <cmath>

extern "C" {
#include "platform.h"

#include "common/axis.h"
#include "common/maths.h"

#include "pg/pg.h"
#include "pg/imu.h"

#include "fc/runtime_config.h"

#include "flight/imu.h"

#include "io/gps.h"

#include "sensors/acceleration.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"

void imuComputeRotationMatrix(void);
void imuUpdateEulerAngles(void);
float imuCalcKpGain(timeUs_t currentTimeUs, bool useAcc, const float *gyroAverage);

extern quaternion q;
extern bool attitudeIsEstablished;
}

#include "gtest/gtest.h"

static const float sqrt2over2 = sqrtf(2) / 2.0f;

// Sensor inputs, set by the tests
static float accInput[XYZ_AXIS_COUNT];
static bool  accHasData;
static uint32_t sensorMask;

extern "C" {
gyro_t gyro;
acc_t acc;
mag_t mag;
gpsSolutionData_t gpsSol;

uint8_t stateFlags;
uint8_t armingFlags;

bool sensors(uint32_t mask) { return sensorMask & mask; }

bool accGetAccumulationAverage(float *average)
{
    for (int i = 0; i < XYZ_AXIS_COUNT; i++)
        average[i] = accInput[i];
    return accHasData;
}

static bool throttleOff = true;
static uint8_t motorCount = 1;
bool isThrottleOff(void) { return throttleOff; }
uint8_t getMotorCount(void) { return motorCount; }

bool compassIsHealthy(void) { return false; }
bool gpsRescueDisableMag(void) { return false; }
void schedulerIgnoreTaskStateTime(void) {}
timeUs_t micros(void) { return 0; }
timeMs_t millis(void) { return 0; }
}

static void setQ(float w, float x, float y, float z)
{
    q.w = w; q.x = x; q.y = y; q.z = z;
}

/** Quaternion -> rotation matrix -> Euler angles **/

TEST(FlightImuTest, RotationMatrixIdentity)
{
    setQ(1, 0, 0, 0);
    imuComputeRotationMatrix();

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            EXPECT_FLOAT_EQ(i == j ? 1.0f : 0.0f, rMat[i][j]) << i << "," << j;
}

TEST(FlightImuTest, RotationMatrixYaw90)
{
    setQ(sqrt2over2, 0, 0, sqrt2over2);
    imuComputeRotationMatrix();

    const float expected[3][3] = { { 0, -1, 0 }, { 1, 0, 0 }, { 0, 0, 1 } };
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            EXPECT_NEAR(expected[i][j], rMat[i][j], 1e-6f) << i << "," << j;
}

TEST(FlightImuTest, RotationMatrixRoll60)
{
    setQ(0.866f, 0.5f, 0, 0);
    imuComputeRotationMatrix();

    const float expected[3][3] = { { 1, 0, 0 }, { 0, 0.5f, -0.866f }, { 0, 0.866f, 0.5f } };
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            EXPECT_NEAR(expected[i][j], rMat[i][j], 1e-3f) << i << "," << j;
}

TEST(FlightImuTest, EulerAnglesLevel)
{
    setQ(1, 0, 0, 0);
    imuComputeRotationMatrix();
    imuUpdateEulerAngles();

    EXPECT_EQ(0, attitude.values.roll);
    EXPECT_EQ(0, attitude.values.pitch);
    EXPECT_EQ(0, attitude.values.yaw);
}

TEST(FlightImuTest, EulerAnglesYaw)
{
    // Yaw is reported 0..3600
    memset(rMat, 0, sizeof(rMat));
    rMat[0][0] = sqrt2over2;
    rMat[0][1] = sqrt2over2;
    rMat[1][0] = -sqrt2over2;
    rMat[1][1] = sqrt2over2;
    rMat[2][2] = 1;
    imuUpdateEulerAngles();

    EXPECT_EQ(0, attitude.values.roll);
    EXPECT_EQ(0, attitude.values.pitch);
    EXPECT_EQ(450, attitude.values.yaw);

    rMat[1][0] = sqrt2over2;
    rMat[0][1] = -sqrt2over2;
    imuUpdateEulerAngles();
    EXPECT_EQ(3150, attitude.values.yaw);
}

TEST(FlightImuTest, EulerAnglesRoll)
{
    // 30 degrees about X
    setQ(cosf(M_PIf / 12), sinf(M_PIf / 12), 0, 0);
    imuComputeRotationMatrix();
    imuUpdateEulerAngles();

    EXPECT_NEAR(300, attitude.values.roll, 1);
    EXPECT_NEAR(0, attitude.values.pitch, 1);
}

/** Attitude ready / upside down (isUpright() is isAttitudeEstimateReady() in Wingflight) **/

TEST(FlightImuTest, AttitudeReadyAndUpsideDown)
{
    sensorMask = SENSOR_ACC;

    attitudeIsEstablished = true;
    setQ(1, 0, 0, 0);
    imuComputeRotationMatrix();
    EXPECT_FLOAT_EQ(1.0f, getCosTiltAngle());
    EXPECT_TRUE(isAttitudeEstimateReady());
    EXPECT_FALSE(isUpsidedown());

    // Rolled 180 degrees
    setQ(0, 1, 0, 0);
    imuComputeRotationMatrix();
    EXPECT_FLOAT_EQ(-1.0f, getCosTiltAngle());
    EXPECT_TRUE(isUpsidedown());

    // No attitude yet: not ready, and not known to be upside down
    attitudeIsEstablished = false;
    EXPECT_FALSE(isAttitudeEstimateReady());
    EXPECT_FALSE(isUpsidedown());

    // Without an accelerometer there is no attitude to wait for
    sensorMask = 0;
    EXPECT_TRUE(isAttitudeEstimateReady());
    EXPECT_FALSE(isUpsidedown());
}

/** Attitude estimator **/

class ImuEstimatorTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        imuConfigure();
        imuInit();

        memset(&gyro, 0, sizeof(gyro));
        memset(&acc, 0, sizeof(acc));
        acc.dev.acc_1G_rec = 1.0f;    // acc input in g
        acc.isAccelUpdatedAtLeastOnce = true;
        sensorMask = SENSOR_ACC;
        accHasData = true;
        armingFlags = 0;

        // The estimator keeps its last update time and the attitude across
        // tests: run one level step so neither depends on the test before
        setQ(1, 0, 0, 0);
        imuComputeRotationMatrix();
        setGravity(0, 0, 1);
        now += 1000;
        imuUpdateAttitude(now);
        setQ(1, 0, 0, 0);
        imuComputeRotationMatrix();
    }

    void setGravity(float x, float y, float z)
    {
        accInput[X] = x;
        accInput[Y] = y;
        accInput[Z] = z;
    }

    // Run the estimator at 1 kHz
    void run(float seconds)
    {
        for (int i = 0; i < seconds * 1000; i++) {
            now += 1000;
            imuUpdateAttitude(now);
        }
    }

    static timeUs_t now;
};

timeUs_t ImuEstimatorTest::now = 0;

TEST_F(ImuEstimatorTest, StaysLevel)
{
    setGravity(0, 0, 1);
    run(1);

    EXPECT_EQ(0, attitude.values.roll);
    EXPECT_EQ(0, attitude.values.pitch);
    EXPECT_NEAR(1.0f, getCosTiltAngle(), 1e-4f);
}

TEST_F(ImuEstimatorTest, ConvergesToRoll)
{
    setGravity(0, sinf(DEGREES_TO_RADIANS(30)), cosf(DEGREES_TO_RADIANS(30)));
    run(5);

    EXPECT_NEAR(300, attitude.values.roll, 2);
    EXPECT_NEAR(0, attitude.values.pitch, 2);
}

TEST_F(ImuEstimatorTest, ConvergesToPitch)
{
    setGravity(sinf(DEGREES_TO_RADIANS(20)), 0, cosf(DEGREES_TO_RADIANS(20)));
    run(5);

    EXPECT_NEAR(0, attitude.values.roll, 2);
    EXPECT_NEAR(-200, attitude.values.pitch, 2);
}

TEST_F(ImuEstimatorTest, IgnoresAccOutsideOneG)
{
    // 1.5 g is rejected as unhealthy: attitude is held, not pulled to the tilt
    setGravity(0, 1.5f * sinf(DEGREES_TO_RADIANS(30)), 1.5f * cosf(DEGREES_TO_RADIANS(30)));
    run(2);

    EXPECT_EQ(0, attitude.values.roll);
}

TEST_F(ImuEstimatorTest, IntegratesGyro)
{
    // No acc correction: one second at +90 deg/s turns 90 degrees. Gyro Z is
    // right-handed (counter-clockwise from above), heading grows clockwise.
    accHasData = false;
    gyro.gyroADCf[Z] = 90;
    run(1);

    EXPECT_NEAR(2700, attitude.values.yaw, 5);
    EXPECT_EQ(0, attitude.values.roll);
    EXPECT_EQ(0, attitude.values.pitch);
}

/** Accelerometer gain: disarmed gain only while at rest **/

class ImuKpGainTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        imuConfigure();
        imuInit();
        armingFlags = 0;
        throttleOff = true;
        motorCount = 1;
        t = 1000000;
        kp = imuConfig()->dcm_kp / 10000.0f;
    }

    // One update at 1 kHz
    float step(float gyroDps = 0, bool accHealthy = true)
    {
        const float g[XYZ_AXIS_COUNT] = { gyroDps, -gyroDps, gyroDps };
        t += 1000;
        return imuCalcKpGain(t, accHealthy, g);
    }

    // Updates for the given time, returning the gain of the last one
    float hold(int ms, float gyroDps = 0, bool accHealthy = true)
    {
        float k = 0;
        for (int i = 0; i < ms; i++)
            k = step(gyroDps, accHealthy);
        return k;
    }

    timeUs_t t;
    float kp;
};

TEST_F(ImuKpGainTest, NotAtRestAtPowerUp)
{
    // At rest from power-up: armed gain until 0.25 s have passed
    EXPECT_FLOAT_EQ(kp, step());
    EXPECT_FLOAT_EQ(kp, hold(249));
    EXPECT_FLOAT_EQ(10 * kp, step());
    EXPECT_FLOAT_EQ(10 * kp, hold(1000));
}

TEST_F(ImuKpGainTest, GyroAtLimitIsAtRest)
{
    hold(250, 5);
    EXPECT_FLOAT_EQ(10 * kp, step(5));
}

TEST_F(ImuKpGainTest, MovingEndsAtRestAtOnce)
{
    hold(500);
    EXPECT_FLOAT_EQ(10 * kp, step());

    // One update above 5 deg/s drops to the armed gain and restarts the 0.25 s
    EXPECT_FLOAT_EQ(kp, step(6));
    EXPECT_FLOAT_EQ(kp, hold(250));
    EXPECT_FLOAT_EQ(10 * kp, step());
}

TEST_F(ImuKpGainTest, AccOutsideOneGEndsAtRest)
{
    hold(500);
    EXPECT_FLOAT_EQ(kp, step(0, false));
    EXPECT_FLOAT_EQ(kp, hold(250));
    EXPECT_FLOAT_EQ(10 * kp, step());
}

TEST_F(ImuKpGainTest, ThrottleUpEndsAtRest)
{
    hold(500);
    throttleOff = false;
    EXPECT_FLOAT_EQ(kp, step());
    EXPECT_FLOAT_EQ(kp, hold(1000));

    throttleOff = true;
    EXPECT_FLOAT_EQ(kp, hold(250));
    EXPECT_FLOAT_EQ(10 * kp, step());
}

TEST_F(ImuKpGainTest, NoMotorCountsAsThrottleLow)
{
    motorCount = 0;
    throttleOff = false;
    hold(250);
    EXPECT_FLOAT_EQ(10 * kp, step());
}

TEST_F(ImuKpGainTest, KeepsMovingKeepsArmedGain)
{
    // Carried around: the gyro keeps exceeding the limit every now and then
    for (int i = 0; i < 20; i++) {
        EXPECT_FLOAT_EQ(kp, hold(200));
        EXPECT_FLOAT_EQ(kp, step(30));
    }
}

TEST_F(ImuKpGainTest, ArmedUsesArmedGain)
{
    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_FLOAT_EQ(kp, hold(1000));
}

TEST_F(ImuKpGainTest, ReLevelAfterDisarmUnchanged)
{
    ENABLE_ARMING_FLAG(ARMED);
    hold(100);
    DISABLE_ARMING_FLAG(ARMED);

    // At rest since the 0.1 s armed: armed gain until 0.25 s at rest, then the disarmed gain
    EXPECT_FLOAT_EQ(kp, hold(150));
    EXPECT_FLOAT_EQ(10 * kp, hold(101));
    // After 0.25 s quiet from disarm, the high reset gain for 0.5 s, then the disarmed still gain
    EXPECT_FLOAT_EQ(25.0f, hold(499));
    EXPECT_FLOAT_EQ(10 * kp, hold(2));
}

TEST_F(ImuEstimatorTest, NoAccelerometer)
{
    // Without an accelerometer the estimator does not run
    sensorMask = 0;
    gyro.gyroADCf[X] = 100;
    run(1);

    EXPECT_EQ(0, attitude.values.roll);
}
