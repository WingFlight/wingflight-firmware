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

#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "gtest/gtest.h"
#include "gmock/gmock.h"

float throttle;

// Dummies
extern "C" {
#include "pg/pid.h"
#include "flight/pid.h"
#include "sensors/gyro.h"
#include "io/gps.h"
#include "fc/runtime_config.h"
#include "flight/reverse_flight.h"

extern pidData_t pid;
gpsSolutionData_t gpsSol;

// IMU and altitude estimate, for prop-hang detection. rMat[2][0] is the nose-up component.
float rMat[3][3];
float mockVario = 0;
bool mockHasAltitude = true;
float getVario(void) { return mockVario; }
bool hasEstimatedAltitude(void) { return mockHasAltitude; }
bool gyroOverflowDetected(void) { return false; }
void beeperConfirmationBeeps(uint8_t) {}
float getThrottle(void) { return throttle; }
void governorInitProfile(const pidProfile_t *) {}
void levelingInit(const pidProfile_t *) {}
void INIT_CODE rescueInitProfile(const pidProfile_t *) {}
bool isSpooledUp(void) { return true; }
void setpointInitProfile(void) {}
bool isAirborne(void) { return true; }
float getMotor1Speedf(void) { return 0; }
float rescueApply(uint8_t, float setpoint) { return setpoint; }
float angleModeApply(int, float pidSetpoint) { return pidSetpoint; }
void angleModeReset(void) {}
bool benchCheck = false;
bool levelingBenchCheck(void) { return benchCheck; }
float getSpoolUpRatio(void) { return 1.0f; }
float mixerGetInput(uint8_t) { return 0.0; }
bool mixerSaturated(uint8_t) { return false; }
bool stabilizationBypassed = false;
bool mixerStabilizationBypassed(void) { return stabilizationBypassed; }
void attHoldInit(const pidProfile_t *) {}
float attHoldApply(int, float pidSetpoint) { return pidSetpoint; }
float attHoldIDecayScale(int) { return 1.0f; }
bool mockAttHoldHolding = false;
bool attHoldIsHolding(int) { return mockAttHoldHolding; }
void dampedLockInit(const dampedLockConfig_t *) {}
float mockDampedLockSurface = 0;
float mockDampedLockWeight[3] = { -1, -1, -1 };
float mockCommanded[3];    // the rotation the lock is told the stick explains
void dampedLockUpdate(const float *rate, const float *commanded, bool damped, float release)
{
    memcpy(mockCommanded, commanded, sizeof(mockCommanded));
    mockDampedLockWeight[0] = rate && damped ? 1.0f - release : 0;
    mockDampedLockWeight[1] = mockDampedLockWeight[2] = rate && damped ? 1.0f : 0;
}
float dampedLockApply(int) { return mockDampedLockSurface; }
uint8_t getCurrentPidProfileIndex(void) { return 0; }
void changePidProfile(uint8_t) {}
} // extern "C"

// Mocks
class MockInterface {
  public:
    MOCK_METHOD(float, getDeflection, (int axis), ());
} *g_mock = nullptr;

extern "C" {
// Fixed 1000Hz
gyro_t gyro = {.targetLooptime = 1000000 / 1000};
pidProfile_t *mockPidProfile = pidProfilesMutable(0);
pidProfile_t *currentPidProfile = mockPidProfile;

// Yaw setpoint has the opposite sign to the stick, as in setpointUpdate()
float getSetpoint(int axis) { return g_mock->getDeflection(axis) * 360 * (axis == 2 ? -1 : 1); }
// The throw path (setpoint.c): linear here (no expo), scaled to the same 360 deg/s full rate
float mockThrow = 0.5f;
float mockThrowScale = 1.0f;   // for a throw path that differs from the rate path
float getThrowSetpoint(int axis) { return getSetpoint(axis) * mockThrowScale; }
float getSetpointFullRate(int) { return 360; }
float getStickThrow(int) { return mockThrow; }
float getDeflection(int axis) { return g_mock->getDeflection(axis); }
float getRcDeflection(int axis) { return g_mock ? g_mock->getDeflection(axis) : 0; }
float getRcControlDeflection(int axis) { return getRcDeflection(axis); }
float mockTrim = 0;    // roll only
float getTrimSurfaceOffset(int axis) { return axis == 0 ? mockTrim : 0.0f; }
}

TEST(Empty, BuildTest) {}

TEST(PIDScaleTest, YawUsesFixedWingGainScale)
{
    EXPECT_FLOAT_EQ(YAW_P_TERM_SCALE, ROLL_P_TERM_SCALE);
    EXPECT_FLOAT_EQ(YAW_P_TERM_SCALE, PITCH_P_TERM_SCALE);
    EXPECT_FLOAT_EQ(YAW_I_TERM_SCALE, ROLL_I_TERM_SCALE);
    EXPECT_FLOAT_EQ(YAW_I_TERM_SCALE, PITCH_I_TERM_SCALE);
    EXPECT_FLOAT_EQ(YAW_F_TERM_SCALE, ROLL_F_TERM_SCALE);
    EXPECT_FLOAT_EQ(YAW_F_TERM_SCALE, PITCH_F_TERM_SCALE);
    EXPECT_FLOAT_EQ(YAW_B_TERM_SCALE, ROLL_B_TERM_SCALE);
    EXPECT_FLOAT_EQ(YAW_B_TERM_SCALE, PITCH_B_TERM_SCALE);
    EXPECT_FLOAT_EQ(YAW_D_TERM_SCALE, PITCH_D_TERM_SCALE);
    EXPECT_FLOAT_EQ(YAW_D_TERM_SCALE, ROLL_D_TERM_SCALE);
}

// 4xN matrix for PID input/output
using PIDIO = std::array<std::vector<float>, 4>;

using ::testing::StrictMock;

class PIDTestBase : public ::testing::Test {
  public:
    // RATE base mode unless a test says otherwise: most tests here are of the rate loop
    void SetUp() override {
        // Each test starts at power-on. Profile loads deliberately retain
        // controller state, including filters from the previous manoeuvre.
        pid = {};
        g_mock = &mock;
        pgResetAll();
        mockThrow = 0.5f;
        flightModeFlags = 0;
        ENABLE_FLIGHT_MODE(RATE_MODE);
        pidInit(mockPidProfile);
    }
    void TearDown() override
    {
        g_mock = nullptr;
        flightModeFlags = 0;
    }
    PIDIO getResponse(PIDIO &input)
    {
        PIDIO output;

        uint32_t time = 0;
        for (size_t i = 0; i < input[0].size(); i++) {
            time += gyro.targetLooptime;
            for (int axis = 0; axis < 4; axis++) {
                EXPECT_CALL(mock, getDeflection(axis))
                    .WillRepeatedly(testing::Return(input[axis][i]));
            }
            pidController(mockPidProfile, time);
            for (int axis = 0; axis < 4; axis++) {
                output[axis].push_back(pidGetOutput(axis));
            }
        }

        return output;
    }
    StrictMock<MockInterface> mock;
};

TEST_F(PIDTestBase, Mode0)
// Mode 0 sanity check
{
    mockPidProfile->pid_mode = 0;
    mockPidProfile->pid[0].F = 1;
    pidLoadProfile(mockPidProfile);

    PIDIO input;
    for (int i = 0; i < 100; i++) {
        input[0].push_back(0);
        input[1].push_back(0);
        input[2].push_back(0);
        input[3].push_back(0);
    }
    for (int i = 0; i < 100; i++) {
        input[0].push_back(1);
        input[1].push_back(1);
        input[2].push_back(1);
        input[3].push_back(1);
    }

    PIDIO output = getResponse(input);
    for (int i = 0; i < 100; i++) {
        EXPECT_EQ(output[0][i], 0);
    }
    for (int i = 100; i < 200; i++) {
        EXPECT_NE(output[0][i], 0);
    }
}

class PIDFBTest : public PIDTestBase {
  public:
};

TEST_F(PIDFBTest, B)
// Basic B test
{
    mockPidProfile->pid_mode = 3;
    mockPidProfile->pid[0].P = 0;
    mockPidProfile->pid[0].I = 0;
    mockPidProfile->pid[0].D = 0;
    mockPidProfile->pid[0].F = 0;
    mockPidProfile->pid[0].B = 100;
    mockPidProfile->bterm_cutoff[0] = 30;
    pidLoadProfile(mockPidProfile);

    PIDIO input;
    for (int i = 0; i < 500; i++) {
        input[0].push_back(0);
        input[1].push_back(0);
        input[2].push_back(0);
        input[3].push_back(0);
    }
    for (int i = 0; i < 500; i++) {
        input[0].push_back(1);
        input[1].push_back(1);
        input[2].push_back(1);
        input[3].push_back(1);
    }

    PIDIO output = getResponse(input);
    // This test is a NOP so far.
}

class PIDBypassTest : public PIDTestBase {
  public:
    void TearDown() override
    {
        stabilizationBypassed = false;
        PIDTestBase::TearDown();
    }
    // Roll I-term accumulator after holding a stick step with only I active
    float rollAxisErrorAfterStep(bool bypassed)
    {
        stabilizationBypassed = bypassed;
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 0;
            mockPidProfile->pid[axis].I = 0;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        mockPidProfile->pid[0].I = 100;
        pidInit(mockPidProfile);

        PIDIO input;
        for (int i = 0; i < 200; i++) {
            for (int axis = 0; axis < 4; axis++) {
                input[axis].push_back(0.1f);
            }
        }
        getResponse(input);
        return pidGetAxisData()[0].axisError;
    }
};

TEST_F(PIDBypassTest, ItermWindsUpInStabilizedFlight)
{
    EXPECT_GT(rollAxisErrorAfterStep(false), 0);
}

TEST_F(PIDBypassTest, ItermHeldWhileManualOrPassthrough)
{
    EXPECT_FLOAT_EQ(rollAxisErrorAfterStep(true), 0);
}

class PIDAttenuationTest : public PIDTestBase {
  public:
    // Steady roll output with only one term active, after a small stick step
    float rollOutputAt(uint8_t tpaGain, int sample)
    {
        mockPidProfile->fw_tpa_gain = tpaGain;
        pidInit(mockPidProfile);

        PIDIO input;
        for (int i = 0; i < 50; i++) {
            for (int axis = 0; axis < 4; axis++) {
                input[axis].push_back(0);
            }
        }
        for (int i = 0; i < 200; i++) {
            for (int axis = 0; axis < 4; axis++) {
                input[axis].push_back(0.01f);
            }
        }
        return getResponse(input)[0][sample];
    }

    void onlyRoll(uint16_t F, uint16_t B)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 0;
            mockPidProfile->pid[axis].I = 0;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        mockPidProfile->pid[0].F = F;
        mockPidProfile->pid[0].B = B;
    }
};

TEST_F(PIDAttenuationTest, ThrottleAttenuationScalesF)
{
    onlyRoll(100, 0);
    const float full = rollOutputAt(100, 240);
    const float half = rollOutputAt(50, 240);
    EXPECT_GT(full, 0);
    EXPECT_NEAR(half, full * 0.5f, fabsf(full) * 1e-4f);
}

TEST_F(PIDAttenuationTest, ThrottleAttenuationScalesB)
{
    onlyRoll(0, 100);
    const float full = rollOutputAt(100, 52);
    const float half = rollOutputAt(50, 52);
    EXPECT_GT(full, 0);
    EXPECT_NEAR(half, full * 0.5f, fabsf(full) * 1e-4f);
}

TEST_F(PIDAttenuationTest, AttenuationNeverDropsBelowFloor)
{
    // 10 % is below anything the CLI allows, standing in for a curve point near zero
    onlyRoll(100, 0);
    const float full = rollOutputAt(100, 240);
    const float floored = rollOutputAt(10, 240);
    EXPECT_GT(full, 0);
    EXPECT_NEAR(floored, full * PID_ATTENUATION_MIN, fabsf(full) * 1e-4f);
}

TEST_F(PIDAttenuationTest, BenchCheckIgnoresAttenuation)
{
    // A setup wizard forcing ANGLE: the gyro check must not shrink with the idle TPA
    onlyRoll(100, 0);
    const float full = rollOutputAt(100, 240);
    benchCheck = true;
    const float bench = rollOutputAt(25, 240);
    benchCheck = false;
    EXPECT_GT(full, 0);
    EXPECT_NEAR(bench, full, fabsf(full) * 1e-4f);
}

TEST_F(PIDAttenuationTest, ManualFeedforwardIgnoresAttenuation)
{
    onlyRoll(100, 0);
    mockPidProfile->fw_tpa_gain = 100;
    pidLoadProfile(mockPidProfile);
    const float full = pidGetFeedforward(0, 100);
    mockPidProfile->fw_tpa_gain = 25;
    pidLoadProfile(mockPidProfile);
    EXPECT_GT(full, 0);
    EXPECT_FLOAT_EQ(pidGetFeedforward(0, 100), full);
}

class PIDSnapRelaxTest : public PIDTestBase {
  public:
    void TearDown() override
    {
        for (int axis = 0; axis < 3; axis++) {
            gyro.gyroADCf[axis] = 0;
        }
        PIDTestBase::TearDown();
    }
    // Roll P and axis error with the roll stick at 0.8 throughout, pitch and yaw following
    // lagMs later, and the roll gyro steady at gyroScale x the roll setpoint
    pidAxisData_t rollAfterSnap(uint8_t strength, int lagMs, float gyroScale)
    {
        return axisAfterSnap(0, strength, lagMs, gyroScale);
    }
    // The same for any axis: all sticks at 0.8 once the lag has passed (roll from the
    // start), and this axis's gyro steady at gyroScale x its setpoint
    pidAxisData_t axisAfterSnap(int gyroAxis, uint8_t strength, int lagMs, float gyroScale)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 50;
            mockPidProfile->pid[axis].I = 50;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        snapRelaxConfigsMutable(0)->strength = strength;
        pidInit(mockPidProfile);

        gyro.gyroADCf[gyroAxis] = 0.8f * 360 * (gyroAxis == 2 ? -1 : 1) * gyroScale;

        PIDIO input;
        for (int i = 0; i < lagMs + 200; i++) {
            input[0].push_back(0.8f);
            input[1].push_back(i >= lagMs ? 0.8f : 0);
            input[2].push_back(i >= lagMs ? 0.8f : 0);
            input[3].push_back(0);
        }
        getResponse(input);
        return pidGetAxisData()[gyroAxis];
    }
};

TEST_F(PIDSnapRelaxTest, OverspeedNotFoughtAfterSnap)
{
    // Airframe rolling at twice the commanded rate: P and I push back unless relaxed
    const pidAxisData_t off = rollAfterSnap(0, 0, 2.0f);
    EXPECT_LT(off.P, 0);
    EXPECT_LT(off.axisError, 0);

    const pidAxisData_t on = rollAfterSnap(100, 0, 2.0f);
    EXPECT_FLOAT_EQ(on.P, 0);
    EXPECT_FLOAT_EQ(on.axisError, 0);
}

TEST_F(PIDSnapRelaxTest, HelpingFeedbackKept)
{
    // Airframe slower than commanded: feedback adds to the stick, so it is left alone
    const pidAxisData_t off = rollAfterSnap(0, 0, 0.5f);
    const pidAxisData_t on = rollAfterSnap(100, 0, 0.5f);
    EXPECT_GT(off.P, 0);
    EXPECT_FLOAT_EQ(on.P, off.P);
    EXPECT_FLOAT_EQ(on.axisError, off.axisError);
}

TEST_F(PIDSnapRelaxTest, YawOverspeedNotFought)
{
    // Airframe out-yawing the rudder stick: yaw feedback pushes back unless relaxed. The yaw
    // setpoint has the opposite sign to the stick, so this also checks the snap direction.
    const pidAxisData_t off = axisAfterSnap(2, 0, 0, 2.0f);
    EXPECT_GT(off.P, 0);

    const pidAxisData_t on = axisAfterSnap(2, 100, 0, 2.0f);
    EXPECT_FLOAT_EQ(on.P, 0);
    EXPECT_FLOAT_EQ(on.axisError, 0);
}

TEST_F(PIDSnapRelaxTest, YawHelpingFeedbackKept)
{
    // Yaw lagging the stick, as in most logged snaps: feedback adds rudder and is left alone
    const pidAxisData_t off = axisAfterSnap(2, 0, 0, 0.5f);
    const pidAxisData_t on = axisAfterSnap(2, 100, 0, 0.5f);
    EXPECT_LT(off.P, 0);
    EXPECT_FLOAT_EQ(on.P, off.P);
    EXPECT_FLOAT_EQ(on.axisError, off.axisError);
}

TEST_F(PIDSnapRelaxTest, PartialStrength)
{
    const pidAxisData_t off = rollAfterSnap(0, 0, 2.0f);
    const pidAxisData_t half = rollAfterSnap(50, 0, 2.0f);
    EXPECT_NEAR(half.P, off.P * 0.5f, fabsf(off.P) * 1e-3f);
}

TEST_F(PIDSnapRelaxTest, SlowBuildUpIsNotASnap)
{
    // Pitch and yaw arriving 600 ms after roll is outside the default 400 ms window
    const pidAxisData_t off = rollAfterSnap(0, 600, 2.0f);
    const pidAxisData_t on = rollAfterSnap(100, 600, 2.0f);
    EXPECT_LT(on.P, 0);
    EXPECT_FLOAT_EQ(on.P, off.P);
}

TEST_F(PIDSnapRelaxTest, StaggeredInputInsideWindowIsASnap)
{
    const pidAxisData_t on = rollAfterSnap(100, 250, 2.0f);
    EXPECT_FLOAT_EQ(on.P, 0);
}

class PIDSnapRelaxFadeTest : public PIDSnapRelaxTest {
  public:
    // Roll overspinning at twice the setpoint through a 200 ms snap, then sticks centred for
    // 100 ms of the fade with hold 1000 ms, then the settings reloaded mid-fade (as a profile
    // switch or a settings write does) and one more cycle. Returns the roll data of that cycle.
    pidAxisData_t rollAfterHoldChange(uint8_t strength, uint16_t holdAfter, uint8_t strengthAfter)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 50;
            mockPidProfile->pid[axis].I = 50;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        snapRelaxConfigsMutable(0)->strength = strength;
        snapRelaxConfigsMutable(0)->hold = 1000;
        pidInit(mockPidProfile);

        gyro.gyroADCf[0] = 0.8f * 360 * 2.0f;

        PIDIO input;
        for (int i = 0; i < 300; i++) {
            const float stick = (i < 200) ? 0.8f : 0;
            input[0].push_back(stick);
            input[1].push_back(stick);
            input[2].push_back(stick);
            input[3].push_back(0);
        }
        getResponse(input);

        snapRelaxConfigsMutable(0)->strength = strengthAfter;
        snapRelaxConfigsMutable(0)->hold = holdAfter;
        pidLoadProfile(mockPidProfile);

        PIDIO one;
        for (int axis = 0; axis < 4; axis++) {
            one[axis].push_back(0);
        }
        getResponse(one);
        return pidGetAxisData()[0];
    }
};

TEST_F(PIDSnapRelaxFadeTest, ShorterHoldMidFadeKeepsFeedbackDirection)
{
    // Unrelaxed, P opposes the overspin
    const pidAxisData_t off = rollAfterHoldChange(0, 100, 0);
    ASSERT_LT(off.P, 0);

    // 100 ms into a 1000 ms fade 0.9 of it is left; on a 100 ms hold the next cycle leaves 0.89,
    // so 50 % strength relaxes 0.445 of P. Dividing the time left by the new hold instead gave a
    // relax of 4.5, which turned P around to push with the overspin.
    const pidAxisData_t on = rollAfterHoldChange(100, 100, 50);
    EXPECT_LT(on.P, 0);
    EXPECT_NEAR(on.P, off.P * (1.0f - 0.5f * 0.89f), fabsf(off.P) * 1e-3f);
}

TEST_F(PIDSnapRelaxFadeTest, ZeroHoldMidFadeEndsTheRelax)
{
    // A hold of 0 ends the fade at once instead of dividing by zero
    const pidAxisData_t off = rollAfterHoldChange(0, 0, 0);
    const pidAxisData_t on = rollAfterHoldChange(100, 0, 100);
    EXPECT_TRUE(std::isfinite(on.P));
    EXPECT_FLOAT_EQ(on.P, off.P);
}

class PIDPropHangTest : public PIDTestBase {
  public:
    void TearDown() override
    {
        for (int axis = 0; axis < 3; axis++) {
            gyro.gyroADCf[axis] = 0;
        }
        rMat[2][0] = 0;
        mockVario = 0;
        mockHasAltitude = true;
        DISABLE_FLIGHT_MODE(ANGLE_MODE);
        PIDTestBase::TearDown();
    }
    // Sticks centred for 2 s with the airframe torque-rolling at rollRate (and pitching at
    // 50 deg/s, yawing at yawRate), nose-up component noseUp and vertical speed vario, which
    // swings by +-varioSwing every 100 ms. Returns the roll, pitch and yaw axis data at the end.
    std::array<pidAxisData_t, 3> afterHang(uint8_t strength, float noseUp, float vario,
                                           float rollRate = -100, float yawRate = 0, float varioSwing = 0)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 50;
            mockPidProfile->pid[axis].I = 50;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        propHangConfigsMutable(0)->strength = strength;
        pidInit(mockPidProfile);

        rMat[2][0] = noseUp;
        gyro.gyroADCf[0] = rollRate;
        gyro.gyroADCf[1] = -50;
        gyro.gyroADCf[2] = yawRate;

        for (int chunk = 0; chunk < 20; chunk++) {
            mockVario = vario + ((chunk & 1) ? varioSwing : -varioSwing);
            PIDIO input;
            for (int i = 0; i < 100; i++) {
                for (int axis = 0; axis < 4; axis++) {
                    input[axis].push_back(0);
                }
            }
            getResponse(input);
        }
        return { pidGetAxisData()[0], pidGetAxisData()[1], pidGetAxisData()[2] };
    }
};

TEST_F(PIDPropHangTest, HangReleasesOnlyRollLock)
{
    DISABLE_FLIGHT_MODE(RATE_MODE);
    afterHang(100, 1.0f, 0);
    EXPECT_FLOAT_EQ(mockDampedLockWeight[0], 0);
    EXPECT_FLOAT_EQ(mockDampedLockWeight[1], 1);
    EXPECT_FLOAT_EQ(mockDampedLockWeight[2], 1);
}

TEST_F(PIDPropHangTest, HangReleasesRollI)
{
    // Off, roll I builds to hold the airframe against the torque
    const float off = afterHang(0, 1.0f, 0)[0].axisError;
    EXPECT_GT(off, 10);

    // On, roll I is held back and bled off once the hang is detected
    const float on = afterHang(100, 1.0f, 0)[0].axisError;
    EXPECT_LT(fabsf(on), off * 0.1f);
}

TEST_F(PIDPropHangTest, UpLineIsNotAHang)
{
    // Nose just as vertical but climbing at 10 m/s
    const float off = afterHang(0, 1.0f, 10.0f)[0].axisError;
    const float on = afterHang(100, 1.0f, 10.0f)[0].axisError;
    EXPECT_FLOAT_EQ(on, off);
}

TEST_F(PIDPropHangTest, NoseOutsideAngleIsNotAHang)
{
    // 45 deg from vertical, beyond the default 20 deg
    const float off = afterHang(0, 0.707f, 0)[0].axisError;
    const float on = afterHang(100, 0.707f, 0)[0].axisError;
    EXPECT_FLOAT_EQ(on, off);
}

TEST_F(PIDPropHangTest, NeedsAltitudeEstimate)
{
    // Without one an up-line can't be told from a hang
    mockHasAltitude = false;
    const float off = afterHang(0, 1.0f, 0)[0].axisError;
    const float on = afterHang(100, 1.0f, 0)[0].axisError;
    EXPECT_FLOAT_EQ(on, off);
}

TEST_F(PIDPropHangTest, NotInAngleMode)
{
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    const float off = afterHang(0, 1.0f, 0)[0].axisError;
    const float on = afterHang(100, 1.0f, 0)[0].axisError;
    EXPECT_FLOAT_EQ(on, off);
}

TEST_F(PIDPropHangTest, RollOnly)
{
    // Pitch I is untouched while hanging
    const float off = afterHang(0, 1.0f, 0)[1].axisError;
    const float on = afterHang(100, 1.0f, 0)[1].axisError;
    EXPECT_GT(off, 10);
    EXPECT_FLOAT_EQ(on, off);
}

TEST_F(PIDPropHangTest, NoisyVarioIsStillAHang)
{
    // The vario swinging +-3 m/s around zero, as in the hang logs
    const float off = afterHang(0, 1.0f, 0, -100, 0, 3.0f)[0].axisError;
    const float on = afterHang(100, 1.0f, 0, -100, 0, 3.0f)[0].axisError;
    EXPECT_GT(fabsf(off), 10);
    EXPECT_LT(fabsf(on), fabsf(off) * 0.1f);
}

TEST_F(PIDPropHangTest, FastTorqueRollHoldsYawI)
{
    // Rolling at 600 deg/s with the coning share on the yaw gyro: yaw I doesn't build
    const float off = afterHang(0, 1.0f, 0, -600, -60)[2].axisError;
    const float on = afterHang(100, 1.0f, 0, -600, -60)[2].axisError;
    EXPECT_GT(fabsf(off), 10);
    EXPECT_LT(fabsf(on), fabsf(off) * 0.4f);    // only the 0.5 s before the hang is detected
}

TEST_F(PIDPropHangTest, SlowTorqueRollKeepsYawI)
{
    // Below PROP_HANG_YAW_ROLL_RATE yaw I builds as usual, so a yaw trim is still learned
    const float off = afterHang(0, 1.0f, 0, -100, -60)[2].axisError;
    const float on = afterHang(100, 1.0f, 0, -100, -60)[2].axisError;
    EXPECT_FLOAT_EQ(on, off);
}

class PIDPropHangFadeTest : public PIDPropHangTest {
  public:
    // A 1 s hang, then climbing out for 400 ms: the 1 s vario smoothing passes
    // PROP_HANG_VARIO_MAX after about 220 ms, so that leaves about 180 ms of a 1000 ms fade. Then
    // the fade time reloaded
    // mid-fade (profile switch or settings write) and one more cycle. Returns roll I before and
    // after that cycle.
    std::array<float, 2> rollIAroundFadeChange(uint16_t fadeAfter)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 50;
            mockPidProfile->pid[axis].I = 50;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        propHangConfigsMutable(0)->strength = 100;
        propHangConfigsMutable(0)->fade = 1000;
        pidInit(mockPidProfile);

        rMat[2][0] = 1.0f;
        gyro.gyroADCf[0] = -100;

        PIDIO input;
        for (int i = 0; i < 1000; i++) {
            for (int axis = 0; axis < 4; axis++) {
                input[axis].push_back(0);
            }
        }
        mockVario = 0;
        getResponse(input);

        PIDIO fade;
        for (int i = 0; i < 400; i++) {
            for (int axis = 0; axis < 4; axis++) {
                fade[axis].push_back(0);
            }
        }
        mockVario = 10.0f;
        getResponse(fade);
        const float before = pidGetAxisData()[0].axisError;

        propHangConfigsMutable(0)->fade = fadeAfter;
        pidLoadProfile(mockPidProfile);

        PIDIO one;
        for (int axis = 0; axis < 4; axis++) {
            one[axis].push_back(0);
        }
        getResponse(one);
        return { before, pidGetAxisData()[0].axisError };
    }
};

TEST_F(PIDPropHangFadeTest, ShorterFadeMidFadeDoesNotReverseI)
{
    // The roll error is positive (torque rolling left), so roll I may only grow, slowly, while
    // the relax fades. Dividing the time left by the new fade gave a relax of 9, which drove the
    // I input negative: -0.8 deg in this one cycle.
    const std::array<float, 2> i = rollIAroundFadeChange(100);
    EXPECT_GT(i[1], i[0] - 0.01f);
}

TEST_F(PIDPropHangFadeTest, ZeroFadeMidFadeEndsTheRelax)
{
    // A fade of 0 ends the relax at once instead of dividing by zero: I builds unrelaxed
    const std::array<float, 2> i = rollIAroundFadeChange(0);
    EXPECT_TRUE(std::isfinite(i[1]));
    EXPECT_GT(i[1], i[0]);
}

// Reverse flight (4D): the stick moves the surfaces the same way in both directions,
// only the gyro's correction reverses, and the stick stays live while the gyro is off.
class PIDReverseFlightTest : public PIDTestBase {
  public:
    void SetUp() override
    {
        PIDTestBase::SetUp();
        reverseFlightConfig_t config = {};
        config.throttle_mode = THROTTLE_MODE_BIDIRECTIONAL;
        config.throttle_deadband = 40;
        config.throttle_reverse_hysteresis = 50;
        config.throttle_reverse_limit = 100;
        config.reverse_motor_time = 80;
        config.reverse_time_constant = 400;
            config.reverse_fade = 15;
        reverseFlightInit(&config);
    }
    void TearDown() override
    {
        reverseFlightConfig_t config = {};
        config.throttle_mode = THROTTLE_MODE_NORMAL;
        reverseFlightInit(&config);
        mockTrim = 0;
        mockDampedLockSurface = 0;
        for (int axis = 0; axis < 3; axis++) {
            gyro.gyroADCf[axis] = 0;
        }
        PIDTestBase::TearDown();
    }
    // Armed and airborne, holding the throttle stick (us from neutral)
    void fly(float stickUs, float seconds)
    {
        for (int i = 0; i < lrintf(seconds * 1000); i++) {
            reverseFlightUpdate(reverseFlightMapStick(stickUs, 459), true, true, 0.001f);
        }
    }
    void onlyRoll(uint16_t P, uint16_t F)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 0;
            mockPidProfile->pid[axis].I = 0;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        mockPidProfile->pid[0].P = P;
        mockPidProfile->pid[0].F = F;
        pidInit(mockPidProfile);
    }
    // Roll, pitch and yaw at P, I and D 50, snap relax at this strength
    void snapGains(uint8_t strength)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 50;
            mockPidProfile->pid[axis].I = 50;
            mockPidProfile->pid[axis].D = 50;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        snapRelaxConfigsMutable(0)->strength = strength;
        pidInit(mockPidProfile);
    }
    // All three sticks at 0.8 (a snap) for ms, the roll gyro at gyroStart + gyroStep per ms
    pidAxisData_t snapRoll(int ms, float gyroStart, float gyroStep)
    {
        uint32_t time = 0;
        for (int i = 0; i < ms; i++) {
            time += gyro.targetLooptime;
            gyro.gyroADCf[0] = gyroStart + gyroStep * i;
            for (int axis = 0; axis < 4; axis++) {
                EXPECT_CALL(mock, getDeflection(axis))
                    .WillRepeatedly(testing::Return(axis < 3 ? 0.8f : 0));
            }
            pidController(mockPidProfile, time);
        }
        return pidGetAxisData()[0];
    }
    // Steady roll output for a roll stick deflection and roll gyro rate
    float rollOutput(float stick, float gyroRate)
    {
        gyro.gyroADCf[0] = gyroRate;
        PIDIO input;
        for (int i = 0; i < 300; i++) {
            input[0].push_back(stick);
            for (int axis = 1; axis < 4; axis++) {
                input[axis].push_back(0);
            }
        }
        return getResponse(input)[0].back();
    }
};

TEST_F(PIDReverseFlightTest, StickMovesSurfaceTheSameWayInReverse)
{
    onlyRoll(0, 100);
    fly(300, 2.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_FORWARD);
    const float forward = rollOutput(0.1f, 0);

    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    const float reverse = rollOutput(0.1f, 0);

    EXPECT_GT(forward, 0);
    EXPECT_NEAR(reverse, forward, fabsf(forward) * 1e-4f);
}

TEST_F(PIDReverseFlightTest, GyroCorrectionReversesInReverse)
{
    onlyRoll(100, 0);
    fly(300, 2.0f);
    const float forward = rollOutput(0, 100);

    fly(-300, 3.0f);
    const float reverse = rollOutput(0, 100);

    EXPECT_LT(forward, 0);      // against the rotation
    EXPECT_NEAR(reverse, -forward, fabsf(forward) * 1e-3f);
}

TEST_F(PIDReverseFlightTest, StickAndGyroTogetherInReverse)
{
    // P sees the stick too: in reverse the stick part stays, the gyro part flips
    onlyRoll(100, 100);
    fly(300, 2.0f);
    const float stickOnly = rollOutput(0.1f, 0);
    const float gyroOnly = rollOutput(0, 100);
    fly(-300, 3.0f);
    EXPECT_NEAR(rollOutput(0.1f, 100), stickOnly - gyroOnly, fabsf(stickOnly) * 1e-3f);
}

TEST_F(PIDReverseFlightTest, HandoverKeepsStickDropsGyro)
{
    onlyRoll(0, 100);
    fly(300, 2.0f);
    const float forward = rollOutput(0.1f, 0);

    // Snap to reverse: the aircraft still moves forward, the surface factor is 0
    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_NEAR(rollOutput(0.1f, 0), forward, fabsf(forward) * 1e-4f);

    onlyRoll(100, 0);
    EXPECT_FLOAT_EQ(rollOutput(0, 100), 0);
}

// In reverse the stick's command is turned into the aircraft's frame, so the snap direction
// is too: feedback against an overspeeding snap is relaxed there as forward (P and I with the
// gyro past the setpoint, D with it still speeding up), and helping feedback is kept.
TEST_F(PIDReverseFlightTest, SnapRelaxInReverse)
{
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    ASSERT_LT(reverseFlightGetStickSign(0), 0);
    const float setpoint = -0.8f * 360;   // the roll stick's command in the aircraft's frame

    snapGains(0);
    const pidAxisData_t off = snapRoll(200, setpoint * 2, 0);
    EXPECT_GT(off.P, 0);
    EXPECT_GT(off.axisError, 0);
    snapGains(0);
    EXPECT_GT(snapRoll(200, setpoint * 2, setpoint * 0.01f).D, 0);

    snapGains(100);
    const pidAxisData_t on = snapRoll(200, setpoint * 2, 0);
    EXPECT_FLOAT_EQ(on.P, 0);
    EXPECT_FLOAT_EQ(on.axisError, 0);
    snapGains(100);
    EXPECT_FLOAT_EQ(snapRoll(200, setpoint * 2, setpoint * 0.01f).D, 0);

    // Slower than commanded: feedback adds to the stick and stays
    snapGains(100);
    EXPECT_LT(snapRoll(200, setpoint * 0.5f, 0).P, 0);
}

// The direction is turned where it is used, so a snap held through a reversal stays relaxed
TEST_F(PIDReverseFlightTest, SnapRelaxFollowsAReversal)
{
    fly(300, 2.0f);
    snapGains(100);
    EXPECT_FLOAT_EQ(snapRoll(200, 0.8f * 360 * 2, 0).P, 0);

    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    const pidAxisData_t after = snapRoll(200, -0.8f * 360 * 2, 0);
    EXPECT_FLOAT_EQ(after.P, 0);
    EXPECT_FLOAT_EQ(after.D, 0);
}

// ANGLE takes the stick as an angle, and its leveling fades with the factor. The stick
// still moves the surface in the handover, as in rate flight.
TEST_F(PIDReverseFlightTest, HandoverKeepsStickInAngleMode)
{
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    onlyRoll(0, 100);
    fly(300, 2.0f);
    const float forward = rollOutput(0.1f, 0);
    EXPECT_GT(forward, 0);

    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_NEAR(rollOutput(0.1f, 0), forward, fabsf(forward) * 1e-4f);
    EXPECT_FLOAT_EQ(rollOutput(0, 0), 0);
}

// With P on the rate error the stick loses P's share of its throw while the factor fades:
// the stick feed puts back F's share only. In DAMPED the stick's throw is F's alone, the same forward, through the handover and in reverse.
TEST_F(PIDReverseFlightTest, DamperKeepsStickThrowThroughHandover)
{
    onlyRoll(100, 100);
    fly(300, 2.0f);
    const float rateForward = rollOutput(0.1f, 0);
    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_LT(rollOutput(0.1f, 0), rateForward * 0.9f);

    reverseFlightReset();
    DISABLE_FLIGHT_MODE(RATE_MODE);
    onlyRoll(100, 100);
    fly(300, 2.0f);
    const float forward = rollOutput(0.1f, 0);
    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_NEAR(rollOutput(0.1f, 0), forward, fabsf(forward) * 1e-4f);
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    EXPECT_NEAR(rollOutput(0.1f, 0), forward, fabsf(forward) * 1e-4f);
}

// In reverse only the damping reverses: the surface moves against the rotation in the
// aircraft's frame, so the other way round than forward
TEST_F(PIDReverseFlightTest, DamperReversesOnlyTheGyro)
{
    DISABLE_FLIGHT_MODE(RATE_MODE);
    onlyRoll(100, 100);
    fly(300, 2.0f);
    const float forward = rollOutput(0, 100);
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    EXPECT_LT(forward, 0);
    EXPECT_NEAR(rollOutput(0, 100), -forward, fabsf(forward) * 1e-3f);
}

// The commanded rotation is the aircraft's: in reverse the stick turns it the other way round, and
// in the handover, with the aircraft's answer uncertain, nothing counts as commanded
TEST_F(PIDReverseFlightTest, CommandedRateInReverse)
{
    DISABLE_FLIGHT_MODE(RATE_MODE);
    stickRateConfigsMutable(0)->rate[0] = 400;
    onlyRoll(100, 100);
    fly(300, 2.0f);
    rollOutput(1.0f, 200);
    EXPECT_GT(mockCommanded[0], 100);
    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    rollOutput(1.0f, 200);
    EXPECT_FLOAT_EQ(mockCommanded[0], 0);
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    rollOutput(1.0f, 200);
    EXPECT_FLOAT_EQ(mockCommanded[0], 0);
    rollOutput(1.0f, -200);
    EXPECT_LT(mockCommanded[0], -100);
}

// Falling out of a reverse hang the aircraft still turns fast when the thrust goes forward
// again. On a coupled axis (rudder linked to the gimbal yaw) the gyro is already back on in
// the handover, and I used to integrate the left-over rotation to its limit.
TEST_F(PIDReverseFlightTest, HandoverHoldsCoupledAxisI)
{
    reverseFlightConfig_t config = {};
    config.throttle_mode = THROTTLE_MODE_BIDIRECTIONAL;
    config.throttle_deadband = 40;
    config.throttle_reverse_hysteresis = 50;
    config.throttle_reverse_limit = 100;
    config.reverse_motor_time = 80;
    config.reverse_time_constant = 400;
    config.reverse_fade = 15;
    config.reverse_gyro[0] = REVERSE_GYRO_THRUST;  // roll coupled, so the onlyRoll() helpers apply
    reverseFlightInit(&config);

    onlyRoll(0, 0);
    mockPidProfile->pid[0].I = 100;
    pidInit(mockPidProfile);

    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);

    // Throttle forward: thrust follows within the motor time, the aircraft still moves backwards
    fly(300, 0.1f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    ASSERT_GT(fabsf(reverseFlightGetAxisFactor(0)), REVERSE_FLIGHT_ITERM_HOLD);
    rollOutput(0, 300);
    EXPECT_FLOAT_EQ(pidGetAxisData()[0].axisError, 0);

    // Once it flies forward, I builds as usual
    fly(300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_FORWARD);
    rollOutput(0, 300);
    EXPECT_GT(fabsf(pidGetAxisData()[0].axisError), 10);
}

// The reverse prop torque is the same on every reverse leg: a reversal starts the new leg
// from the I learned in that direction, not from zero
TEST_F(PIDReverseFlightTest, ReversalRestoresTheTrimOfTheNewDirection)
{
    onlyRoll(0, 0);
    mockPidProfile->pid[0].I = 100;
    pidInit(mockPidProfile);

    // Reverse leg: the torque rolls the aircraft, roll I builds against it
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    for (int i = 0; i < 10; i++) {
        rollOutput(0, 100);
    }
    const float reverseI = pidGetAxisData()[0].axisError;
    ASSERT_GT(fabsf(reverseI), 10);

    // Forward: nothing learned for forward yet, so it starts from zero
    fly(300, 0.001f);
    ASSERT_TRUE(reverseFlightJustReversed());
    rollOutput(0, 0);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_FLOAT_EQ(pidGetAxisData()[0].axisError, 0);

    // A forward trim the other way
    fly(300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_FORWARD);
    for (int i = 0; i < 10; i++) {
        rollOutput(0, -100);
    }
    const float forwardI = pidGetAxisData()[0].axisError;
    ASSERT_LT(forwardI * reverseI, 0);

    // Back to reverse: starts from the reverse trim (a 1 s average of the 3 s leg)
    fly(-300, 0.001f);
    ASSERT_TRUE(reverseFlightJustReversed());
    rollOutput(0, 0);
    const float restored = pidGetAxisData()[0].axisError;
    EXPECT_GT(restored * reverseI, 0);
    EXPECT_GT(fabsf(restored), fabsf(reverseI) * 0.5f);
    EXPECT_LE(fabsf(restored), fabsf(reverseI) + 1e-3f);

    // And forward again from the forward trim
    fly(300, 0.001f);
    rollOutput(0, 0);
    EXPECT_GT(pidGetAxisData()[0].axisError * forwardI, 0);

    // A new flight starts from zero
    for (int i = 0; i < 10; i++) {
        reverseFlightUpdate(0, false, false, 0.001f);
    }
    rollOutput(0, 0);
    fly(-300, 3.0f);
    fly(300, 0.001f);
    rollOutput(0, 0);
    EXPECT_FLOAT_EQ(pidGetAxisData()[0].axisError, 0);
}

// With reverse thrust the aircraft hangs tail up: the prop-hang relax releases roll I there too
TEST_F(PIDReverseFlightTest, ReverseHangReleasesRollI)
{
    auto rollIAfterHang = [this](uint8_t strength, float noseUp) {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 50;
            mockPidProfile->pid[axis].I = 50;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        propHangConfigsMutable(0)->strength = strength;
        pidInit(mockPidProfile);
        rMat[2][0] = noseUp;
        mockVario = 0;
        gyro.gyroADCf[0] = -100;
        PIDIO input;
        for (int i = 0; i < 2000; i++) {
            for (int axis = 0; axis < 4; axis++) {
                input[axis].push_back(0);
            }
        }
        getResponse(input);
        rMat[2][0] = 0;
        return pidGetAxisData()[0].axisError;
    };

    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetDirection(), -1);

    // Tail up: a hang
    const float off = rollIAfterHang(0, -1.0f);
    EXPECT_GT(fabsf(off), 10);
    EXPECT_LT(fabsf(rollIAfterHang(100, -1.0f)), fabsf(off) * 0.1f);

    // Nose up on reverse thrust is no hang (sliding down tail first)
    EXPECT_FLOAT_EQ(rollIAfterHang(100, 1.0f), rollIAfterHang(0, 1.0f));
}

TEST_F(PIDReverseFlightTest, GroundInReverseReversesGyroOnly)
{
    onlyRoll(100, 100);
    const float stickForward = rollOutput(0.1f, 0);
    const float gyroForward = rollOutput(0, 100);

    // Armed, on the ground, stick past the flip point below neutral
    for (int i = 0; i < 100; i++) {
        reverseFlightUpdate(reverseFlightMapStick(-75, 459), true, false, 0.001f);
    }
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_GROUND);
    ASSERT_EQ(reverseFlightGetDirection(), -1);

    EXPECT_NEAR(rollOutput(0.1f, 0), stickForward, fabsf(stickForward) * 1e-3f);
    EXPECT_NEAR(rollOutput(0, 100), -gyroForward, fabsf(gyroForward) * 1e-3f);
}

// reverse_roll_stick ON: the aircraft answers the stick the same way in both directions,
// so the surface moves the other way flying backwards
TEST_F(PIDReverseFlightTest, ReversedStickMovesSurfaceTheOtherWayInReverse)
{
    reverseFlightConfig_t config = {};
    config.throttle_mode = THROTTLE_MODE_BIDIRECTIONAL;
    config.throttle_deadband = 40;
    config.throttle_reverse_hysteresis = 50;
    config.throttle_reverse_limit = 100;
    config.reverse_motor_time = 80;
    config.reverse_time_constant = 400;
    config.reverse_fade = 15;
    config.reverse_stick[0] = 1;
    reverseFlightInit(&config);

    onlyRoll(0, 100);
    fly(300, 2.0f);
    const float forward = rollOutput(0.1f, 0);

    // Handover: gyro off, the stick still works the way the surface does (still forward)
    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_NEAR(rollOutput(0.1f, 0), forward, fabsf(forward) * 1e-4f);

    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    EXPECT_GT(forward, 0);
    EXPECT_NEAR(rollOutput(0.1f, 0), -forward, fabsf(forward) * 1e-4f);

    // The gyro still reverses as without the stick setting
    onlyRoll(100, 0);
    fly(300, 3.0f);
    const float gyroForward = rollOutput(0, 100);
    fly(-300, 3.0f);
    EXPECT_NEAR(rollOutput(0, 100), -gyroForward, fabsf(gyroForward) * 1e-3f);
}

// reverse_roll_gyro NONE (differential thrust): nothing reverses, stick or gyro
TEST_F(PIDReverseFlightTest, NoneAxisKeepsStickAndGyroInReverse)
{
    reverseFlightConfig_t config = {};
    config.throttle_mode = THROTTLE_MODE_BIDIRECTIONAL;
    config.throttle_deadband = 40;
    config.throttle_reverse_hysteresis = 50;
    config.throttle_reverse_limit = 100;
    config.reverse_motor_time = 80;
    config.reverse_time_constant = 400;
    config.reverse_fade = 15;
    config.reverse_gyro[0] = REVERSE_GYRO_NONE;
    config.reverse_stick[0] = 1;
    reverseFlightInit(&config);

    onlyRoll(100, 100);
    fly(300, 2.0f);
    const float forward = rollOutput(0.1f, 100);
    fly(-300, 3.0f);
    EXPECT_NEAR(rollOutput(0.1f, 100), forward, fabsf(forward) * 1e-3f);
}

// DAMPED flies the throw, whatever F is, in every phase of a reversal
TEST_F(PIDReverseFlightTest, DampedKeepsThrowThroughReversal)
{
    DISABLE_FLIGHT_MODE(RATE_MODE);
    onlyRoll(50, 20);
    const float throwOutput = mockThrow * 0.4f;

    fly(300, 2.0f);
    EXPECT_NEAR(rollOutput(0.4f, 0), throwOutput, 1e-5f);
    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_NEAR(rollOutput(0.4f, 0), throwOutput, 1e-5f);
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    EXPECT_NEAR(rollOutput(0.4f, 0), throwOutput, 1e-5f);
}

// The same for one axis kept DAMPED under the RATE switch
TEST_F(PIDReverseFlightTest, DampedAxisInRateKeepsThrowThroughReversal)
{
    onlyRoll(50, 20);
    pidAxisConfigsMutable(0)->rate_mode[0] = 0;
    pidInit(mockPidProfile);
    const float throwOutput = mockThrow * 0.4f;

    fly(300, 2.0f);
    EXPECT_NEAR(rollOutput(0.4f, 0), throwOutput, 1e-5f);
    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_NEAR(rollOutput(0.4f, 0), throwOutput, 1e-5f);
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    EXPECT_NEAR(rollOutput(0.4f, 0), throwOutput, 1e-5f);
    // the damping turns round with the direction of flight
    EXPECT_GT(rollOutput(0, 100), 0);
}

// B follows the stick, so it kicks the surface the same way in both directions
TEST_F(PIDReverseFlightTest, BoostKeepsStickDirectionInReverse)
{
    auto kick = [this]() {
        onlyRoll(0, 0);
        mockPidProfile->pid[0].B = 100;
        pidInit(mockPidProfile);
        PIDIO input;
        for (int i = 0; i < 60; i++) {
            input[0].push_back(i < 50 ? 0 : 0.01f);
            for (int axis = 1; axis < 4; axis++) {
                input[axis].push_back(0);
            }
        }
        return getResponse(input)[0][51];
    };

    fly(300, 2.0f);
    const float forward = kick();
    EXPECT_GT(forward, 0);
    fly(-300, 3.0f);
    EXPECT_NEAR(kick(), forward, fabsf(forward) * 1e-3f);

    // Changing to DAMPED mid-stick fades B out without a kick of its own, in reverse too
    pidInit(mockPidProfile);
    rollOutput(0.5f, 0);
    DISABLE_FLIGHT_MODE(RATE_MODE);
    mockThrowScale = 0.5f;
    PIDIO held;
    for (int i = 0; i < 200; i++) {
        held[0].push_back(0.5f);
        for (int axis = 1; axis < 4; axis++) {
            held[axis].push_back(0);
        }
    }
    getResponse(held);
    EXPECT_NEAR(pidGetAxisData()[0].B, 0, 1e-5f);
    mockThrowScale = 1.0f;
}

// The captured trim is stick, not gyro: it holds the surface through every phase, and turns
// only where the stick does
TEST_F(PIDReverseFlightTest, TrimSurfaceFollowsTheStick)
{
    onlyRoll(0, 0);
    mockTrim = 0.1f;
    fly(300, 2.0f);
    EXPECT_NEAR(rollOutput(0, 0), 0.1f, 1e-6f);
    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_NEAR(rollOutput(0, 0), 0.1f, 1e-6f);
    fly(-300, 3.0f);
    EXPECT_NEAR(rollOutput(0, 0), 0.1f, 1e-6f);

    reverseFlightConfig_t config = {};
    config.throttle_mode = THROTTLE_MODE_BIDIRECTIONAL;
    config.throttle_deadband = 40;
    config.throttle_reverse_hysteresis = 50;
    config.throttle_reverse_limit = 100;
    config.reverse_motor_time = 80;
    config.reverse_time_constant = 400;
    config.reverse_fade = 15;
    config.reverse_stick[0] = 1;
    reverseFlightInit(&config);
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    EXPECT_NEAR(rollOutput(0, 0), -0.1f, 1e-6f);
}

// The DAMPED lock is a gyro correction: off in the handover, turned round in reverse, also with
// reverse_*_stick ON, while the stick's throw and the trim stay where the stick puts them
TEST_F(PIDReverseFlightTest, DampedLockReversesWithTheGyro)
{
    onlyRoll(0, 0);
    mockTrim = 0.1f;
    mockDampedLockSurface = -0.05f;
    fly(300, 2.0f);
    EXPECT_NEAR(rollOutput(0, 0), 0.1f - 0.05f, 1e-6f);
    fly(-362, 0.002f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_HANDOVER);
    EXPECT_NEAR(rollOutput(0, 0), 0.1f, 1e-6f);
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    EXPECT_NEAR(rollOutput(0, 0), 0.1f + 0.05f, 1e-6f);

    reverseFlightConfig_t config = {};
    config.throttle_mode = THROTTLE_MODE_BIDIRECTIONAL;
    config.throttle_deadband = 40;
    config.throttle_reverse_hysteresis = 50;
    config.throttle_reverse_limit = 100;
    config.reverse_motor_time = 80;
    config.reverse_time_constant = 400;
    config.reverse_fade = 15;
    config.reverse_stick[0] = 1;
    reverseFlightInit(&config);
    fly(-300, 3.0f);
    ASSERT_EQ(reverseFlightGetState(), REVERSE_STATE_REVERSE);
    EXPECT_NEAR(rollOutput(0, 0), -0.1f + 0.05f, 1e-6f);
    mockDampedLockSurface = 0;
}

// DAMPED has no I, so a reversal there loads no learned trim, and the trims learned in RATE
// survive it
TEST_F(PIDReverseFlightTest, DampedKeepsLearnedTrimsWithoutI)
{
    onlyRoll(0, 0);
    mockPidProfile->pid[0].I = 100;
    pidInit(mockPidProfile);

    fly(-300, 3.0f);
    for (int i = 0; i < 10; i++) {
        rollOutput(0, 100);
    }
    const float reverseI = pidGetAxisData()[0].axisError;
    ASSERT_GT(fabsf(reverseI), 10);

    DISABLE_FLIGHT_MODE(RATE_MODE);
    rollOutput(0, 100);
    EXPECT_FLOAT_EQ(pidGetAxisData()[0].axisError, 0);
    fly(300, 3.0f);
    fly(-300, 0.001f);
    ASSERT_TRUE(reverseFlightJustReversed());
    rollOutput(0, 100);
    EXPECT_FLOAT_EQ(pidGetAxisData()[0].axisError, 0);
    EXPECT_FLOAT_EQ(pidGetAxisData()[0].I, 0);

    // Back in RATE, the next reversal into reverse starts from the trim learned there
    ENABLE_FLIGHT_MODE(RATE_MODE);
    fly(300, 3.0f);
    rollOutput(0, 0);
    fly(-300, 0.001f);
    rollOutput(0, 0);
    EXPECT_GT(pidGetAxisData()[0].axisError * reverseI, 0);
    EXPECT_GT(fabsf(pidGetAxisData()[0].axisError), fabsf(reverseI) * 0.5f);
}

class PIDItermStickTest : public PIDTestBase {
  public:
    void TearDown() override
    {
        gyro.gyroADCf[0] = 0;
        PIDTestBase::TearDown();
    }
    // Roll axis data after holding the roll stick at stick for 500 ms with the airframe
    // rolling at gyroRate, iterm_stick_limit roll at limit
    pidAxisData_t rollAfterHold(uint8_t limit, float stick, float gyroRate)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 50;
            mockPidProfile->pid[axis].I = 50;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        pidAxisConfigsMutable(0)->iterm_stick_limit[0] = limit;
        pidInit(mockPidProfile);

        gyro.gyroADCf[0] = gyroRate;

        PIDIO input;
        for (int i = 0; i < 500; i++) {
            input[0].push_back(stick);
            input[1].push_back(0);
            input[2].push_back(0);
            input[3].push_back(0);
        }
        getResponse(input);
        return pidGetAxisData()[0];
    }
};

TEST_F(PIDItermStickTest, HeldStickDoesNotWindUpI)
{
    // Airframe rolling at half the commanded rate: I winds up unless the stick limit holds it
    const pidAxisData_t off = rollAfterHold(0, 0.8f, 0.4f * 360);
    EXPECT_GT(off.axisError, 0);

    const pidAxisData_t on = rollAfterHold(50, 0.8f, 0.4f * 360);
    EXPECT_FLOAT_EQ(on.axisError, 0);
    EXPECT_FLOAT_EQ(on.P, off.P);
}

TEST_F(PIDItermStickTest, CentredStickStillTrims)
{
    // Stick centred, airframe drifting: I trims as without the limit
    const pidAxisData_t off = rollAfterHold(0, 0, -50);
    const pidAxisData_t on = rollAfterHold(50, 0, -50);
    EXPECT_GT(off.axisError, 0);
    EXPECT_FLOAT_EQ(on.axisError, off.axisError);
}

TEST_F(PIDItermStickTest, FadesBetweenHalfAndFullLimit)
{
    // Stick at 3/4 of the limit: I builds at about half the rate
    const pidAxisData_t off = rollAfterHold(0, 0.375f, 0);
    const pidAxisData_t on = rollAfterHold(50, 0.375f, 0);
    EXPECT_GT(on.axisError, off.axisError * 0.4f);
    EXPECT_LT(on.axisError, off.axisError * 0.6f);
}

class PIDDamperTest : public PIDTestBase {
  public:
    void TearDown() override
    {
        gyro.gyroADCf[0] = 0;
        mockAttHoldHolding = false;
        mockDampedLockSurface = 0;
        mockDampedLockWeight[0] = mockDampedLockWeight[1] = mockDampedLockWeight[2] = -1;
        DISABLE_FLIGHT_MODE(ANGLE_MODE);
        DISABLE_FLIGHT_MODE(ATTHOLD_MODE);
        PIDTestBase::TearDown();
    }
    // Roll only, P and F, I and D off; weight 100 flies RATE, 0 DAMPED (P's share of the
    // setpoint follows the base mode); authority in percent
    void setup(uint16_t P, uint16_t F, uint8_t weight, uint8_t authority = 100)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 0;
            mockPidProfile->pid[axis].I = 0;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        mockPidProfile->pid[0].P = P;
        mockPidProfile->pid[0].F = F;
        if (weight)
            ENABLE_FLIGHT_MODE(RATE_MODE);
        else
            DISABLE_FLIGHT_MODE(RATE_MODE);
        pidAxisConfigsMutable(0)->gyro_authority[0] = authority;
        pidInit(mockPidProfile);
    }
    // Roll output over ms milliseconds with the roll stick at stick and the gyro at gyroRate
    std::vector<float> roll(float stick, float gyroRate, int ms)
    {
        gyro.gyroADCf[0] = gyroRate;
        PIDIO input;
        for (int i = 0; i < ms; i++) {
            input[0].push_back(stick);
            for (int axis = 1; axis < 4; axis++) {
                input[axis].push_back(0);
            }
        }
        return getResponse(input)[0];
    }
};

TEST_F(PIDDamperTest, StickThrowIndependentOfP)
{
    setup(0, 100, 0);
    const float fOnly = roll(0.5f, 0, 10).back();

    setup(200, 100, 0);
    EXPECT_FLOAT_EQ(roll(0.5f, 0, 10).back(), fOnly);

    // With P on the rate error, P adds to the stick's throw
    setup(200, 100, 100);
    EXPECT_GT(roll(0.5f, 0, 10).back(), fOnly * 1.1f);
}

TEST_F(PIDDamperTest, DampsLikeRateLoopWithStickCentred)
{
    setup(100, 100, 100);
    const float rate = roll(0, 200, 10).back();
    setup(100, 100, 0);
    EXPECT_LT(rate, 0);
    EXPECT_FLOAT_EQ(roll(0, 200, 10).back(), rate);
}

TEST_F(PIDDamperTest, AuthorityCapsFeedbackNotStick)
{
    setup(200, 100, 0, 10);
    EXPECT_NEAR(roll(0, 2000, 10).back(), -0.10f, 1e-5f);

    // The stick keeps its throw on top of the capped feedback
    setup(0, 100, 0, 10);
    const float stick = roll(0.5f, 0, 10).back();
    setup(200, 100, 0, 10);
    EXPECT_NEAR(roll(0.5f, 2000, 10).back(), stick - 0.10f, 1e-5f);
}

TEST_F(PIDDamperTest, ModeSwitchFadesWithoutStep)
{
    // RATE with P on the rate error and no feedforward, then DAMPED: the stick moves the surface
    // through the throw instead. The change fades over 150 ms, no step.
    setup(200, 0, 100);
    const float full = roll(0.5f, 0, 10).back();
    EXPECT_GT(full, 0);

    DISABLE_FLIGHT_MODE(RATE_MODE);
    const std::vector<float> out = roll(0.5f, 0, 200);
    const float damped = mockThrow * 0.5f;
    EXPECT_NEAR(out[0], full, fabsf(full - damped) * 0.02f);
    EXPECT_NEAR(out.back(), damped, 1e-6f);
    for (size_t i = 1; i < out.size(); i++) {
        EXPECT_LT(fabsf(out[i] - out[i - 1]), fabsf(full - damped) * 0.02f);
    }
}

// rate_mode off keeps one axis DAMPED under the RATE switch, the others fly RATE
TEST_F(PIDDamperTest, RateModeIsPerAxis)
{
    auto fly = [this](bool rateSwitch, uint8_t rollRate) {
        setup(100, 60, rateSwitch);
        mockPidProfile->pid[0].I = 100;
        mockPidProfile->pid[1] = mockPidProfile->pid[0];
        pidAxisConfigsMutable(0)->rate_mode[0] = rollRate;
        pidInit(mockPidProfile);
        gyro.gyroADCf[0] = gyro.gyroADCf[1] = 20;
        PIDIO input;
        for (int i = 0; i < 300; i++) {
            input[0].push_back(0.4f);
            input[1].push_back(0.4f);
            input[2].push_back(0);
            input[3].push_back(0);
        }
        const PIDIO out = getResponse(input);
        gyro.gyroADCf[0] = gyro.gyroADCf[1] = 0;
        return std::array<float, 2>{ out[0].back(), out[1].back() };
    };

    const auto damped = fly(false, 1);
    EXPECT_FLOAT_EQ(pidGetAxisData()[0].I, 0);
    const auto rate = fly(true, 1);
    EXPECT_GT(fabsf(rate[0] - damped[0]), 0.01f);
    EXPECT_GT(fabsf(rate[1] - damped[1]), 0.01f);

    const auto mixed = fly(true, 0);
    EXPECT_FLOAT_EQ(mixed[0], damped[0]);
    EXPECT_FLOAT_EQ(pidGetAxisData()[0].I, 0);
    EXPECT_FLOAT_EQ(mixed[1], rate[1]);
    EXPECT_FALSE(pidRateAxis(0));
    EXPECT_TRUE(pidRateAxis(1));

    // Off changes nothing without the RATE switch, and leveling still closes the loop
    EXPECT_EQ(fly(false, 0), damped);
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    EXPECT_TRUE(pidRateAxis(0));
    DISABLE_FLIGHT_MODE(ANGLE_MODE);
}

// A profile with another rate_mode (4D: one profile per direction) fades in, no step
TEST_F(PIDDamperTest, RateModeOfAnotherProfileFades)
{
    setup(200, 0, 100);
    const float full = roll(0.5f, 0, 10).back();
    pidAxisConfigsMutable(0)->rate_mode[0] = 0;
    pidChangeProfile(mockPidProfile);

    const std::vector<float> out = roll(0.5f, 0, 200);
    const float damped = mockThrow * 0.5f;
    EXPECT_NEAR(out.back(), damped, 1e-6f);
    EXPECT_NEAR(out[0], full, fabsf(full - damped) * 0.02f);
    for (size_t i = 1; i < out.size(); i++) {
        EXPECT_LT(fabsf(out[i] - out[i - 1]), fabsf(full - damped) * 0.02f);
    }
}

TEST_F(PIDDamperTest, LevelingAndHoldGetFullWeight)
{
    setup(200, 0, 100);
    const float full = roll(0.5f, 0, 10).back();
    const float damped = mockThrow * 0.5f;

    // ANGLE closes the loop on DAMPED too: rate path, F of RATE (0 here), P on the error
    setup(200, 0, 0);
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    EXPECT_NEAR(roll(0.5f, 0, 200).back(), full, fabsf(full) * 1e-3f);
    DISABLE_FLIGHT_MODE(ANGLE_MODE);
    EXPECT_NEAR(roll(0.5f, 0, 200).back(), damped, 1e-6f);

    // ATT HOLD only while holding, not while the stick still tracks freely. Holding on DAMPED
    // keeps the throw path and adds P on the error.
    ENABLE_FLIGHT_MODE(ATTHOLD_MODE);
    EXPECT_NEAR(roll(0.5f, 0, 200).back(), damped, 1e-6f);
    mockAttHoldHolding = true;
    EXPECT_NEAR(roll(0.5f, 0, 200).back(), damped + full, fabsf(full) * 1e-3f);
}

// DAMPED: the stick's travel is the throw, whatever P, F, master gain or TPA are
TEST_F(PIDDamperTest, DampedThrowIndependentOfGains)
{
    setup(0, 0, 0);
    const float base = roll(0.5f, 0, 10).back();
    EXPECT_NEAR(base, mockThrow * 0.5f, 1e-6f);

    for (uint16_t P : { 0, 100, 400 }) {
        for (uint16_t F : { 0, 75, 200 }) {
            for (uint16_t gain : { 0, 50, 200 }) {
                mockPidProfile->master_gain[0] = gain;
                setup(P, F, 0);
                EXPECT_NEAR(roll(0.5f, 0, 10).back(), base, 1e-6f) << "P " << P << " F " << F << " gain " << gain;
            }
        }
    }
    mockPidProfile->master_gain[0] = 100;
}

// Commanded rotation (damped_stick_rate): the gyro leaves the rotation the stick explains alone
class PIDCommandedRateTest : public PIDDamperTest {
  public:
    void setupRate(uint16_t rate, uint16_t P = 100)
    {
        stickRateConfigsMutable(0)->rate[0] = rate;
        setup(P, 100, 0);
    }
    // P's share of the last output, of the surface travel
    float damping() { return pidGetAxisData()[0].P; }
    // What P gives for a rotation with nothing commanded, once the gyro filter has settled
    float fullDamping(float rate)
    {
        setupRate(0);
        roll(0, rate, 1000);
        return damping();
    }
};

TEST_F(PIDCommandedRateTest, OffByDefault)
{
    for (int i = 0; i < PID_PROFILE_COUNT; i++) {
        for (uint16_t rate : stickRateConfigs(i)->rate) EXPECT_EQ(rate, 0);
    }
    setup(100, 100, 0);
    const float centred = roll(0, 200, 1000).back();
    EXPECT_LT(centred, -0.01f);
    EXPECT_NEAR(roll(1.0f, 200, 1000).back(), mockThrow + centred, 1e-6f);
    EXPECT_FLOAT_EQ(mockCommanded[0], 0);
}

TEST_F(PIDCommandedRateTest, SteadyRotationWithTheStickIsLeftAlone)
{
    for (float dir : { 1.0f, -1.0f }) {
        for (float stick : { 0.5f, 1.0f }) {
            setupRate(400);
            // Slower than the stick asks for: no damping, and nothing added to speed it up
            EXPECT_NEAR(roll(dir * stick, dir * 150, 3000).back(), dir * mockThrow * stick, 1e-5f);
            EXPECT_NEAR(mockCommanded[0], dir * 150, 0.1f);
        }
    }
    setupRate(400);
    EXPECT_FLOAT_EQ(roll(1.0f, 0, 1000).back(), mockThrow);
}

TEST_F(PIDCommandedRateTest, OnlyTheExcessIsDamped)
{
    const float excess = fullDamping(300);
    setupRate(400);
    EXPECT_NEAR(roll(0.5f, 500, 3000).back(), mockThrow * 0.5f + excess, 1e-5f);
    EXPECT_NEAR(mockCommanded[0], 200, 1e-3f);
}

TEST_F(PIDCommandedRateTest, RotationTheStickDoesNotExplainIsDampedInFull)
{
    const float full = fullDamping(200);
    setupRate(400);
    EXPECT_NEAR(roll(0, 200, 1000).back(), full, 1e-6f);
    EXPECT_NEAR(roll(-1.0f, 200, 1000).back(), -mockThrow + full, 1e-6f);
    EXPECT_NEAR(roll(1.0f, -200, 1000).back(), mockThrow - full, 1e-6f);
}

// Letting go of a roll brings all the damping back in the same loop
TEST_F(PIDCommandedRateTest, ReleaseDampsAtOnce)
{
    const float full = fullDamping(300);
    setupRate(400);
    roll(1.0f, 300, 3000);
    EXPECT_NEAR(damping(), 0, 1e-5f);
    EXPECT_NEAR(roll(0, 300, 1).back(), full, 1e-5f);
}

// Only sustained rotation counts: a wobble while holding stick is damped in both directions
TEST_F(PIDCommandedRateTest, WobbleWhileHoldingStickIsDamped)
{
    auto wobble = [this](uint16_t rate, float stick) {
        setupRate(rate);
        double along = 0;
        for (int i = 0; i < 3000; i++) {
            const float g = 100 + 50 * sinf(2 * M_PIf * 4 * i * 0.001f);
            roll(stick, g, 1);
            if (i >= 2000) along += damping() * (g - 100);
        }
        return along;
    };
    const double full = wobble(0, 1.0f);
    ASSERT_LT(full, 0);
    EXPECT_GT(wobble(400, 1.0f) / full, 0.8);
}

TEST_F(PIDCommandedRateTest, TimeIndependentOfLoopRate)
{
    setupRate(400);
    roll(1.0f, 200, 200);
    EXPECT_NEAR(mockCommanded[0], 200 * (1 - expf(-1)), 1.0f);

    gyro.targetLooptime = 250;
    setupRate(400);
    pid.commandedRate[0] = 0;
    roll(1.0f, 200, 800);
    gyro.targetLooptime = 1000;
    EXPECT_NEAR(mockCommanded[0], 200 * (1 - expf(-1)), 1.0f);
}

// RATE and leveling close their own loop: the setting changes nothing there
TEST_F(PIDCommandedRateTest, OnlyInDamped)
{
    for (auto mode : { RATE_MODE, ANGLE_MODE }) {
        float out[2];
        for (int on = 0; on < 2; on++) {
            stickRateConfigsMutable(0)->rate[0] = on ? 400 : 0;
            setup(100, 100, 0);
            ENABLE_FLIGHT_MODE(mode);
            out[on] = roll(0.5f, 150, 1000).back();
            DISABLE_FLIGHT_MODE(mode);
        }
        EXPECT_FLOAT_EQ(out[0], out[1]);
    }
}

// ANGLE levels roll and pitch only, so yaw has no P weight there: its damping must stay whole,
// and the change to and from DAMPED fades
TEST_F(PIDCommandedRateTest, YawDampedInFullInAngle)
{
    auto yaw = [this](int ms) {
        PIDIO input;
        for (int i = 0; i < ms; i++) {
            for (int axis = 0; axis < 4; axis++) input[axis].push_back(axis == 2 ? 1.0f : 0);
        }
        getResponse(input);
        return pidGetAxisData()[2].P;
    };
    float P[2];
    for (int on = 0; on < 2; on++) {
        stickRateConfigsMutable(0)->rate[2] = on ? 200 : 0;
        setup(0, 0, 0);
        mockPidProfile->pid[2].P = 100;
        ENABLE_FLIGHT_MODE(ANGLE_MODE);
        pidInit(mockPidProfile);
        gyro.gyroADCf[2] = -100;
        P[on] = yaw(2000);
    }
    EXPECT_GT(P[0], 0.01f);
    EXPECT_FLOAT_EQ(P[1], P[0]);

    DISABLE_FLIGHT_MODE(ANGLE_MODE);
    EXPECT_NEAR(yaw(3000), 0, 1e-5f);
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    float last = 0;
    for (int i = 0; i < 200; i++) {
        const float now = yaw(1);
        EXPECT_LT(fabsf(now - last), P[0] * 0.03f);
        last = now;
    }
    EXPECT_NEAR(last, P[0], 1e-5f);
    gyro.gyroADCf[2] = 0;
}

// Yaw's gyro and setpoint have the sign opposite to the stick's
TEST_F(PIDCommandedRateTest, YawSign)
{
    stickRateConfigsMutable(0)->rate[2] = 200;
    setup(0, 0, 0);
    PIDIO input;
    for (int i = 0; i < 2000; i++) {
        for (int axis = 0; axis < 4; axis++) input[axis].push_back(axis == 2 ? 1.0f : 0);
    }
    gyro.gyroADCf[2] = -100;
    getResponse(input);
    EXPECT_NEAR(mockCommanded[2], -100, 0.1f);
    gyro.gyroADCf[2] = 100;
    getResponse(input);
    EXPECT_FLOAT_EQ(mockCommanded[2], 0);
    gyro.gyroADCf[2] = 0;
}

// A bad gyro reading clears it and does not stay in the filter; values are clamped on load
TEST_F(PIDCommandedRateTest, BadGyroAndOutOfRangeSetting)
{
    setupRate(400);
    roll(1.0f, 200, 1000);
    ASSERT_GT(mockCommanded[0], 100);
    roll(1.0f, NAN, 1);
    EXPECT_FLOAT_EQ(mockCommanded[0], 0);
    roll(1.0f, 200, 1000);
    EXPECT_GT(mockCommanded[0], 100);

    pid = {};
    setupRate(60000);
    roll(1.0f, 5000, 5000);
    EXPECT_NEAR(mockCommanded[0], DAMPED_STICK_RATE_MAX, 1);
}

TEST_F(PIDCommandedRateTest, CopiedWithTheProfile)
{
    stickRateConfigsMutable(0)->rate[1] = 260;
    pidCopyProfile(1, 0);
    EXPECT_EQ(stickRateConfigs(1)->rate[1], 260);
}

// RATE: F is the feedforward match, the throw at the full-stick rate times F %
TEST_F(PIDDamperTest, RateFeedforwardFromThrow)
{
    setup(0, 100, 100);
    EXPECT_NEAR(roll(1.0f, 0, 10).back(), mockThrow, 1e-6f);
    setup(0, 50, 100);
    EXPECT_NEAR(roll(1.0f, 0, 10).back(), mockThrow * 0.5f, 1e-6f);

    // The throw scales it, the rate doesn't add to it
    mockThrow = 0.8f;
    setup(0, 100, 100);
    EXPECT_NEAR(roll(1.0f, 0, 10).back(), 0.8f, 1e-6f);
}

// With the feedforward at 100 % and the same stick shape, switching DAMPED <-> RATE doesn't move
// the surface at all with the aircraft following the stick
TEST_F(PIDDamperTest, FullFeedforwardSwitchesWithoutStep)
{
    setup(0, 100, 0);
    const float damped = roll(0.7f, 0, 10).back();
    ENABLE_FLIGHT_MODE(RATE_MODE);
    for (float v : roll(0.7f, 0, 200)) {
        EXPECT_NEAR(v, damped, 1e-6f);
    }
}

// B is RATE's: no derivative kick on a stick step in DAMPED, where the surface moves by the
// throw alone; RATE keeps it
TEST_F(PIDDamperTest, BoostOnlyInRate)
{
    setup(0, 0, 0);
    mockPidProfile->pid[0].B = 100;
    mockPidProfile->bterm_cutoff[0] = 30;
    pidInit(mockPidProfile);
    roll(0, 0, 10);
    for (float v : roll(0.5f, 0, 50)) {
        EXPECT_NEAR(v, mockThrow * 0.5f, 1e-6f);
    }

    setup(0, 0, 100);
    mockPidProfile->pid[0].B = 100;
    mockPidProfile->bterm_cutoff[0] = 30;
    pidInit(mockPidProfile);
    roll(0, 0, 10);
    EXPECT_GT(fabsf(roll(0.5f, 0, 50)[0]), 1e-3f);
}

// The DAMPED lock's surface adds on top of the throw, at full weight in DAMPED; where P closes
// the loop (RATE) its weight goes to 0 so it steps aside
TEST_F(PIDDamperTest, DampedLockAddsSurfaceInDamped)
{
    setup(0, 0, 0);
    const float base = roll(0.5f, 0, 10).back();
    mockDampedLockSurface = -0.05f;
    EXPECT_NEAR(roll(0.5f, 0, 10).back(), base - 0.05f, 1e-6f);
    EXPECT_FLOAT_EQ(mockDampedLockWeight[FD_ROLL], 1.0f);

    setup(0, 0, 100);
    roll(0.5f, 0, 10);
    EXPECT_FLOAT_EQ(mockDampedLockWeight[FD_ROLL], 0.0f);

    // Leveling closes the loop on DAMPED too
    setup(0, 0, 0);
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    roll(0.5f, 0, 200);
    EXPECT_NEAR(mockDampedLockWeight[FD_ROLL], 0.0f, 1e-6f);
}

TEST_F(PIDDamperTest, LockYieldsOnAllAxesWhenAnotherModeIsActive)
{
    setup(0, 0, 0);
    for (auto mode : { TRAINER_MODE, ATTHOLD_MODE, LOITER_MODE, RTH_MODE, FAILSAFE_MODE }) {
        ENABLE_FLIGHT_MODE(mode);
        roll(0, 0, 1);
        for (float weight : mockDampedLockWeight) EXPECT_FLOAT_EQ(weight, 0);
        DISABLE_FLIGHT_MODE(mode);
        roll(0, 0, 1);
        for (float weight : mockDampedLockWeight) EXPECT_FLOAT_EQ(weight, 1);
    }
}

class PIDBaseModeITest : public PIDTestBase {
  public:
    void TearDown() override
    {
        gyro.gyroADCf[0] = 0;
        mockAttHoldHolding = false;
        PIDTestBase::TearDown();
    }
    void setupRollI(bool rate)
    {
        mockPidProfile->pid_mode = 1;
        for (int axis = 0; axis < 3; axis++) {
            mockPidProfile->pid[axis].P = 0;
            mockPidProfile->pid[axis].I = 100;
            mockPidProfile->pid[axis].D = 0;
            mockPidProfile->pid[axis].F = 0;
            mockPidProfile->pid[axis].B = 0;
        }
        if (rate)
            ENABLE_FLIGHT_MODE(RATE_MODE);
        else
            DISABLE_FLIGHT_MODE(RATE_MODE);
        pidInit(mockPidProfile);
    }
    pidAxisData_t run(float gyroRate, int ms)
    {
        gyro.gyroADCf[0] = gyroRate;
        PIDIO input;
        for (int i = 0; i < ms; i++) {
            for (int axis = 0; axis < 4; axis++) {
                input[axis].push_back(0);
            }
        }
        getResponse(input);
        return pidGetAxisData()[0];
    }
};

// A trim change (flaps, a radio trim) shows as a steady rotation: RATE integrates it, DAMPED not
TEST_F(PIDBaseModeITest, DampedHasNoI)
{
    setupRollI(true);
    EXPECT_GT(fabsf(run(-20, 1000).axisError), 1);

    setupRollI(false);
    const pidAxisData_t damped = run(-20, 1000);
    EXPECT_FLOAT_EQ(damped.axisError, 0);
    EXPECT_FLOAT_EQ(damped.I, 0);
}

// Leaving RATE fades I out over 150 ms and then clears it, so it can't come back as a bump
TEST_F(PIDBaseModeITest, LeavingRateFadesIOutAndClearsIt)
{
    setupRollI(true);
    const float held = run(-20, 1000).I;
    EXPECT_NE(held, 0);

    DISABLE_FLIGHT_MODE(RATE_MODE);
    const float half = run(0, 75).I;
    // Half faded, a little less with the I decay that keeps running
    EXPECT_GT(fabsf(half), fabsf(held) * 0.3f);
    EXPECT_LT(fabsf(half), fabsf(held) * 0.55f);
    const pidAxisData_t out = run(0, 100);
    EXPECT_FLOAT_EQ(out.I, 0);
    EXPECT_FLOAT_EQ(out.axisError, 0);

    // Back to RATE: starts from zero
    ENABLE_FLIGHT_MODE(RATE_MODE);
    EXPECT_FLOAT_EQ(run(0, 10).axisError, 0);
}

// An ATT HOLD axis holding on DAMPED has I, and loses it again when the stick takes over
TEST_F(PIDBaseModeITest, HoldOnDampedHasIWhileHolding)
{
    setupRollI(false);
    ENABLE_FLIGHT_MODE(ATTHOLD_MODE);
    mockAttHoldHolding = true;
    run(0, 200);    // I fades in first
    EXPECT_GT(fabsf(run(-20, 1000).axisError), 1);

    mockAttHoldHolding = false;
    EXPECT_FLOAT_EQ(run(0, 300).axisError, 0);
}
