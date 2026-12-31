#include <cstring>

#include "gmock/gmock.h"
#include "gtest/gtest.h"

#include "system_response.include/system_response.h"

extern "C" {
#include "flight/setpoint.h"
#include "pg/rates.h"
#include "pg/rx.h"
}

// Dummy functions (no intent to mock) to bypass linking errors.
extern "C" {
float getCosTiltAngle(void) { return 0; }
bool isSpooledUp(void) { return true; }
float pidGetPidFrequency() { return 1000; }
float pidGetDT() { return 1 / pidGetPidFrequency(); }
PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);

// Linear rates. The boost tests keep the default 1, so they see the normalized value (-1, 1).
static float fullStickRate = 1.0f;
float applyRatesCurve(const int, float rcCommandf) { return rcCommandf * fullStickRate; }

static float feedforwardGain = 0.0f;
float pidGetFeedforward(int, float rate) { return feedforwardGain * rate; }

// Throws of rate profile 0
throwConfig_t throwConfigs_SystemArray[CONTROL_RATE_PROFILE_COUNT];
uint8_t getCurrentControlRateProfileIndex(void) { return 0; }

// Flight detection is tested in airborne_unittest.
void airborneInit(void) {}
void airborneUpdate(const float *) {}
float tvPidGetFeedforward(int, float rate) { return feedforwardGain * rate; }
}
// Dummy variables.
uint8_t armingFlags = 0;
uint16_t flightModeFlags = 0;

// Mock interface and their C function stubs
class MockInterface {
  public:
    MOCK_METHOD(float, getRcDeflection, (int axis), ());
} *g_mock = nullptr;

static float mockTrim[3] = {};
static bool mockPilotDemandValid = true;

extern "C" {
float getRcDeflection(int axis) { return g_mock->getRcDeflection(axis); }
float getRcTrimDeflection(int axis) { return axis >= 0 && axis < 3 ? mockTrim[axis] : 0.0f; }
float getRcControlDeflection(int axis)
{
    return mockPilotDemandValid ? g_mock->getRcDeflection(axis) - mockTrim[axis] : 0.0f;
}
bool isRcPilotDemandValid(void) { return mockPilotDemandValid; }
}

// Mocked variables
static controlRateConfig_t controlRateProfile;
controlRateConfig_t *currentControlRateProfile = &controlRateProfile;

using testing::StrictMock;

class SetpointBoostTest : public ::testing::Test {
  public:
    void SetUp() override
    {
        g_mock = &mock;
        memset(mockTrim, 0, sizeof(mockTrim));
        mockPilotDemandValid = true;
        setpointInit();
    }
    void TearDown() override { g_mock = nullptr; }
    void SetBoostParam(uint8_t boost, uint8_t cutoff)
    {
        controlRateProfile.setpoint_boost_gain[0] = boost;
        controlRateProfile.setpoint_boost_cutoff[0] = cutoff;
        setpointInitProfile();
    }
    std::tuple<int, int, float> CalcStepResponse()
    {
        // Output 0 for 1000 iterations
        EXPECT_CALL(mock, getRcDeflection(testing::_))
            .WillRepeatedly(testing::Return(0));
        for (int i = 0; i < 1000; ++i) {
            setpointUpdate();
        }

        // Output 1 for 1000 iterations and analyze the step response
        EXPECT_CALL(mock, getRcDeflection(testing::_))
            .WillRepeatedly(testing::Return(1));
        system_response::SystemResponse sr(
            [](void *) -> float {
                setpointUpdate();
                return getSetpoint(0);
            },
            1000, nullptr, 0.01);
        return {sr.GetSettleTime(), sr.GetOvershootTime(), sr.GetOvershoot()};
    }
    StrictMock<MockInterface> mock;
};

TEST_F(SetpointBoostTest, Boost0)
{
    SetBoostParam(0, 0);
    auto [settle_time, overshoot_time, overshoot] = CalcStepResponse();

    // 10ms settle time and no overshoot
    EXPECT_LT(settle_time, 10);
    EXPECT_LT(overshoot, 0.001);

    std::cout << "Boost 0: " << settle_time << ", " << overshoot_time << ", "
              << overshoot << std::endl;
}

TEST_F(SetpointBoostTest, Boost90)
{
    SetBoostParam(90, 35);
    auto [settle_time, overshoot_time, overshoot] = CalcStepResponse();

    // 50ms settle time and 5% overshoot (estimate)
    EXPECT_LT(settle_time, 50);
    EXPECT_GT(overshoot, 0.05);

    std::cout << "Boost 90: " << settle_time << ", " << overshoot_time << ", "
              << overshoot << std::endl;
}

class ManualDeflectionTest : public ::testing::Test {
  public:
    void SetUp() override
    {
        g_mock = &mock;
        memset(mockTrim, 0, sizeof(mockTrim));
        mockPilotDemandValid = true;
        controlRateProfile = {};
        setThrow(50, 0);
        setpointInit();
    }
    void TearDown() override
    {
        g_mock = nullptr;
        memset(mockTrim, 0, sizeof(mockTrim));
        mockPilotDemandValid = true;
        fullStickRate = 1.0f;
        feedforwardGain = 0.0f;
    }
    void setThrow(uint8_t stickThrow, uint8_t expo)
    {
        throwConfigs_SystemArray[0].stick_throw[0] = stickThrow;
        controlRateProfile.rcExpo[0] = expo;
    }
    // Hold the stick at `stick` until the setpoint settles
    void hold(float stick, float rate, float kf)
    {
        fullStickRate = rate;
        feedforwardGain = kf;
        EXPECT_CALL(mock, getRcDeflection(testing::_))
            .WillRepeatedly(testing::Return(stick));
        for (int i = 0; i < 1000; ++i) {
            setpointUpdate();
        }
        EXPECT_NEAR(getDeflection(0), stick, 1e-3f);
    }
    // MANUAL roll output with the stick held at `stick`
    float manualAt(float stick, float rate, float kf)
    {
        hold(stick, rate, kf);
        return getManualDeflection(0);
    }
    StrictMock<MockInterface> mock;
};

TEST_F(ManualDeflectionTest, FollowsThrow)
{
    // Throw 50 %, no expo: 0.5 travel at full stick, linear below it
    EXPECT_NEAR(manualAt(1.0f, 250, 0.002f), 0.5f, 1e-3f);
    EXPECT_NEAR(manualAt(0.5f, 250, 0.002f), 0.25f, 1e-3f);
}

TEST_F(ManualDeflectionTest, IndependentOfRatesAndF)
{
    // Neither the rates nor F change MANUAL's travel any more
    for (float rate : { 0.0f, 5.0f, 250.0f, 800.0f }) {
        for (float kf : { 0.0f, 0.00125f, 0.005f }) {
            EXPECT_NEAR(manualAt(1.0f, rate, kf), 0.5f, 1e-3f);
        }
    }
}

TEST_F(ManualDeflectionTest, ExpoShapesBelowFullStick)
{
    setThrow(80, 100);
    EXPECT_NEAR(manualAt(1.0f, 250, 0), 0.8f, 1e-3f);
    EXPECT_NEAR(manualAt(0.5f, 250, 0), 0.8f * 0.125f, 1e-3f);
    setThrow(80, 50);
    EXPECT_NEAR(manualAt(0.5f, 250, 0), 0.8f * (0.25f + 0.0625f), 1e-3f);
}

TEST_F(ManualDeflectionTest, ThrowIsClamped)
{
    setThrow(0, 0);
    EXPECT_NEAR(manualAt(1.0f, 250, 0), STICK_THROW_MIN * 0.01f, 1e-3f);
    setThrow(250, 0);
    EXPECT_NEAR(manualAt(1.0f, 250, 0), 1.0f, 1e-3f);
}

TEST_F(ManualDeflectionTest, KeepsStickSign)
{
    EXPECT_NEAR(manualAt(-1.0f, 5, 0.00125f), -0.5f, 1e-3f);
}

// DAMPED's stick setpoint: the throw shape at the full-stick rate, so Kf = throw / full rate
// turns it back into the throw
TEST_F(ManualDeflectionTest, ThrowSetpointIsShapeAtFullRate)
{
    setThrow(50, 100);
    hold(0.5f, 300, 0);
    EXPECT_NEAR(getThrowSetpoint(0), 300 * 0.125f, 1e-2f);
    EXPECT_NEAR(getSetpointFullRate(0), 300, 1e-3f);
    EXPECT_NEAR(getStickThrow(0), 0.5f, 1e-6f);

    // rc_rate 0: the full rate is floored, so the throw path keeps a scale
    hold(1.0f, 0, 0);
    EXPECT_GT(getSetpointFullRate(0), 0);
    EXPECT_NEAR(getThrowSetpoint(0) * getStickThrow(0) / getSetpointFullRate(0), 0.5f, 1e-3f);
}

// MANUAL with bidirectional (4D) throttle: the gimbal gets the TV loop's own full-stick travel,
// and at least 30 % when that is near nothing
TEST_F(ManualDeflectionTest, GimbalFollowsTvFeedforward)
{
    hold(1.0f, 400, 0.002f);
    EXPECT_NEAR(getTvManualDeflection(0), 0.8f, 1e-3f);
    hold(-0.5f, 400, 0.002f);
    EXPECT_NEAR(getTvManualDeflection(0), -0.4f, 1e-3f);
    hold(1.0f, 400, 0);
    EXPECT_NEAR(getTvManualDeflection(0), 0.3f, 1e-3f);
    setThrow(50, 100);
    hold(0.5f, 400, 0.002f);
    EXPECT_NEAR(getTvManualDeflection(0), 0.8f * 0.125f, 1e-3f);
}

// The captured radio trim is removed from the control setpoint and added back as a surface
// offset, while raw stick (pilot + trim) still drives MANUAL.
TEST_F(ManualDeflectionTest, TrimIsRemovedFromControlAndKeptOnTheSurface)
{
    fullStickRate = 250;
    feedforwardGain = 0.002f;
    mockTrim[0] = 0.2f;
    EXPECT_CALL(mock, getRcDeflection(testing::_))
        .WillRepeatedly(testing::Return(0.2f));
    for (int i = 0; i < 1000; ++i) {
        setpointUpdate();
    }

    EXPECT_NEAR(getDeflection(0), 0.0f, 1e-3f);
    EXPECT_NEAR(getSetpoint(0), 0.0f, 1e-3f);
    EXPECT_NEAR(getTrimSurfaceOffset(0), 0.1f, 1e-3f);
    EXPECT_NEAR(getManualDeflection(0), 0.1f, 1e-3f);
}

TEST_F(ManualDeflectionTest, TrimSurfaceFollowsThrowAndExpo)
{
    setThrow(80, 50);
    mockTrim[0] = 0.5f;
    EXPECT_CALL(mock, getRcDeflection(testing::_))
        .WillRepeatedly(testing::Return(0.5f));
    for (int i = 0; i < 1000; ++i) {
        setpointUpdate();
    }

    EXPECT_NEAR(getDeflection(0), 0.0f, 1e-3f);
    EXPECT_NEAR(getTrimSurfaceOffset(0), 0.8f * 0.3125f, 1e-3f);
}

TEST_F(ManualDeflectionTest, FailsafeZerosPilotDemandButKeepsTrimSurface)
{
    mockTrim[0] = 0.1f;
    mockPilotDemandValid = false;
    EXPECT_CALL(mock, getRcDeflection(testing::_))
        .WillRepeatedly(testing::Return(0.5f));
    for (int i = 0; i < 1000; ++i) {
        setpointUpdate();
    }

    EXPECT_NEAR(getDeflection(0), 0.0f, 1e-3f);
    EXPECT_NEAR(getSetpoint(0), 0.0f, 1e-3f);
    EXPECT_NEAR(getTrimSurfaceOffset(0), 0.05f, 1e-3f);
    EXPECT_NEAR(getManualDeflection(0), 0.05f, 1e-3f);
}
