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

/*
 * The rule-based mixer in flight/mixer.c with its real configuration
 * (pg/mixer.c). Everything that feeds it (PID, setpoint, RC, governor,
 * failsafe, wiggle, logic conditions, modes) is stubbed and set per test.
 *
 * Rotorflight's flight_mixer test covers the helicopter swash mixer, which
 * Wingflight does not have; this one is written for the fixed-wing mixer.
 */

#include <cmath>
#include <cstring>

extern "C" {
#include "platform.h"

#include "pg/pg.h"
#include "pg/mixer.h"
#include "pg/motor.h"
#include "pg/pg_ids.h"
#include "pg/reverse_flight.h"

#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/mixer.h"
#include "flight/reverse_flight.h"

#include "rx/rx.h"

int get_ADJUSTMENT_FLAP_COMPENSATION_GAIN(void);
void set_ADJUSTMENT_FLAP_COMPENSATION_GAIN(int value);
int get_ADJUSTMENT_DIFF_THRUST_YAW_GAIN(void);
void set_ADJUSTMENT_DIFF_THRUST_YAW_GAIN(int value);
}

#include "gtest/gtest.h"

// Inputs to the mixer
static float pidOut[3];
static float tvPidOut[3];
static float rcDeflection[4];
static float manualDeflection[3];
static float tvManualDeflection[3];
static float throttle;
static bool failsafeActive;
static float failsafeThrottle;
static bool wiggling;
static float wiggleAxis[3];
static bool logicValue[16];
static bool passthroughMode;
static bool manualMode;
static bool thrustVectorMode;
static timeMs_t nowMs;

extern "C" {
PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);

uint8_t armingFlags;
uint16_t flightModeFlags;
float rcCommand[MAX_SUPPORTED_RC_CHANNEL_COUNT];

timeMs_t millis(void) { return nowMs; }
float pidGetDT(void) { return 0.001f; }

float pidGetOutput(int axis) { return pidOut[axis]; }
float tvPidGetOutput(int axis) { return tvPidOut[axis]; }
float getRcDeflection(int axis) { return rcDeflection[axis]; }
float getManualDeflection(int axis) { return manualDeflection[axis]; }
float getTvManualDeflection(int axis) { return tvManualDeflection[axis]; }
float getThrottle(void) { return throttle; }
float getThrottleSigned(void) { return throttle; }
float governorApply(float value) { return value; }

bool failsafeIsActive(void) { return failsafeActive; }
float failsafeGetThrottle(void) { return failsafeThrottle; }

bool wiggleActive(void) { return wiggling; }
float wiggleGetAxis(int axis) { return wiggleAxis[axis]; }
void wiggleUpdate(timeUs_t) {}
void wiggleInit(void) {}

void logicConditionUpdate(void) {}
bool logicConditionGetValue(int index) { return logicValue[index]; }

bool IS_RC_MODE_ACTIVE(boxId_e box)
{
    return (box == BOXPASSTHROUGH && passthroughMode) || (box == BOXMANUAL && manualMode) ||
        (box == BOXTHRUSTVECTOR && thrustVectorMode);
}
}

class MixerTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        memset(pidOut, 0, sizeof(pidOut));
        memset(tvPidOut, 0, sizeof(tvPidOut));
        memset(rcDeflection, 0, sizeof(rcDeflection));
        memset(manualDeflection, 0, sizeof(manualDeflection));
        memset(tvManualDeflection, 0, sizeof(tvManualDeflection));
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(wiggleAxis, 0, sizeof(wiggleAxis));
        for (auto &v : logicValue) v = true;
        throttle = 0;
        failsafeActive = false;
        failsafeThrottle = 0;
        wiggling = false;
        passthroughMode = false;
        manualMode = false;
        thrustVectorMode = false;
        const reverseFlightConfig_t normalThrottle = {};
        reverseFlightInit(&normalThrottle);
        armingFlags = 0;
        flightModeFlags = 0;
        nowMs = 100000;

        mixerInit();
        for (int i = 1; i < MIXER_INPUT_COUNT; i++) {
            mixerSetOverride(i, MIXER_OVERRIDE_OFF);
        }
        // Run out saturation and rule slew state left by an earlier test
        for (int i = 0; i < 2 * MIXER_SATURATION_TIME; i++) {
            update();
        }
        mixerTakeStabilizedSaturation();
    }

    void update() { mixerUpdate(0); }

    static void clearRules()
    {
        for (int i = 0; i < MIXER_RULE_COUNT; i++) {
            memset(mixerRulesMutable(i), 0, sizeof(mixerRule_t));
        }
        mixerUpdateMapping();
    }

    static mixerRule_t *rule(int index, uint8_t oper, uint8_t input, uint8_t output, int16_t weight, int16_t offset = 0)
    {
        mixerRule_t *r = mixerRulesMutable(index);
        memset(r, 0, sizeof(*r));
        r->oper = oper;
        r->input = input;
        r->output = output;
        r->weight = weight;
        r->weightNeg = weight;
        r->offset = offset;
        mixerCaptureRuleSign(index);
        return r;
    }

    // rcCommand is +-500 around center for a full stick, the mixer input is +-1
    static void setRcChannel(int channel, float value) { rcCommand[channel] = value * 500; }

    static float servo(int index) { return mixerGetServoOutput(index); }
    static float motor(int index) { return mixerGetMotorOutput(index); }
};


/** Default configuration **/

TEST_F(MixerTest, DefaultLayoutIsAileronsElevatorRudderMotor)
{
    pidOut[0] = 0.5f;   // roll
    pidOut[1] = 0.3f;   // pitch
    pidOut[2] = -0.2f;  // yaw
    throttle = 0.6f;
    update();

    EXPECT_FLOAT_EQ(0.5f, servo(0));    // left aileron
    EXPECT_FLOAT_EQ(-0.5f, servo(1));   // right aileron, opposite
    EXPECT_FLOAT_EQ(0.3f, servo(2));    // elevator
    EXPECT_FLOAT_EQ(-0.2f, servo(3));   // rudder
    EXPECT_FLOAT_EQ(0.6f, motor(0));    // motor 1
    EXPECT_FLOAT_EQ(0.0f, servo(4));    // nothing else driven
    EXPECT_FLOAT_EQ(0.0f, motor(1));
}


/** Input limits **/

TEST_F(MixerTest, InputLimitsClampAndSaturate)
{
    pidOut[0] = 1.5f;
    update();
    EXPECT_FLOAT_EQ(1.0f, servo(0));
    EXPECT_FLOAT_EQ(-1.0f, servo(1));
    EXPECT_TRUE(pidAxisSaturated(0));
    EXPECT_FALSE(pidAxisSaturated(1));

    // Telemetry sees it through the latch, set by the next update
    update();
    EXPECT_TRUE(mixerTakeStabilizedSaturation());
    EXPECT_FALSE(mixerTakeStabilizedSaturation());

    // Clears MIXER_SATURATION_TIME updates after the input is back in range
    pidOut[0] = 0.2f;
    for (int i = 0; i < MIXER_SATURATION_TIME; i++) {
        update();
    }
    EXPECT_FALSE(pidAxisSaturated(0));
    EXPECT_FLOAT_EQ(0.2f, servo(0));
}

TEST_F(MixerTest, ThrottleInputNeverNegative)
{
    throttle = -0.2f;
    update();
    EXPECT_FLOAT_EQ(0.0f, motor(0));
    EXPECT_TRUE(mixerSaturated(MIXER_IN_STABILIZED_THROTTLE));
}

TEST_F(MixerTest, NonFiniteInputIsZeroed)
{
    pidOut[0] = NAN;
    pidOut[1] = INFINITY;
    update();
    EXPECT_FLOAT_EQ(0.0f, servo(0));
    EXPECT_FLOAT_EQ(1.0f, servo(2));
    EXPECT_TRUE(pidAxisSaturated(0));
    EXPECT_TRUE(pidAxisSaturated(1));
}


/** Rules **/

TEST_F(MixerTest, RulesRunInOrderSetAddMul)
{
    clearRules();
    const uint8_t out = mixerServoOutputIndex(5);
    rule(0, MIXER_OP_SET, MIXER_IN_RC_CHANNEL_AUX1, out, 500, 100);
    rule(1, MIXER_OP_ADD, MIXER_IN_RC_CHANNEL_AUX1, out, 1000);
    rule(2, MIXER_OP_MUL, MIXER_IN_RC_CHANNEL_AUX2, out, 1000)->weightNeg = 500;

    setRcChannel(CONTROL_CHANNEL_COUNT + 0, 0.5f);   // aux 1
    setRcChannel(CONTROL_CHANNEL_COUNT + 1, -1.0f);  // aux 2
    update();

    // SET (100 + 500 * 0.5) / 1000 = 0.35, ADD 0.5 = 0.85, MUL by weightNeg 500 * -1 = -0.5
    EXPECT_FLOAT_EQ(-0.425f, servo(5));
}

TEST_F(MixerTest, WeightNegForNegativeInput)
{
    clearRules();
    rule(0, MIXER_OP_SET, MIXER_IN_STABILIZED_ROLL, mixerServoOutputIndex(0), 1000)->weightNeg = 250;

    pidOut[0] = 0.4f;
    update();
    EXPECT_FLOAT_EQ(0.4f, servo(0));

    pidOut[0] = -0.4f;
    update();
    EXPECT_FLOAT_EQ(-0.1f, servo(0));
}

TEST_F(MixerTest, InputRateScalesBeforeTheRule)
{
    mixerInputsMutable(MIXER_IN_STABILIZED_PITCH)->rate = 500;
    pidOut[1] = 0.6f;
    update();
    EXPECT_FLOAT_EQ(0.3f, servo(2));
}

TEST_F(MixerTest, CurveIsAppliedBeforeTheWeight)
{
    mixerCurve_t *curve = mixerCurvesMutable(2);
    curve->count = 3;
    curve->points[0] = { -1000, -1000 };
    curve->points[1] = { 0, 200 };
    curve->points[2] = { 1000, 1000 };

    clearRules();
    rule(0, MIXER_OP_SET, MIXER_IN_STABILIZED_ROLL, mixerServoOutputIndex(0), 500)->curve = 3;

    pidOut[0] = 0.0f;
    update();
    EXPECT_NEAR(0.1f, servo(0), 1e-6f);     // curve 0.2, weight 0.5

    pidOut[0] = 0.5f;
    update();
    EXPECT_NEAR(0.3f, servo(0), 1e-6f);     // curve 0.6

    // A rule's curve selects the weight by the curve's output sign
    pidOut[0] = -0.5f;
    update();
    EXPECT_NEAR(-0.2f, servo(0), 1e-6f);    // curve -0.4
}

TEST_F(MixerTest, LogicConditionGatesARule)
{
    clearRules();
    rule(0, MIXER_OP_SET, MIXER_IN_STABILIZED_ROLL, mixerServoOutputIndex(0), 1000);
    rule(1, MIXER_OP_ADD, MIXER_IN_STABILIZED_PITCH, mixerServoOutputIndex(0), 1000)->condition = 3;

    pidOut[0] = 0.2f;
    pidOut[1] = 0.3f;
    update();
    EXPECT_FLOAT_EQ(0.5f, servo(0));

    logicValue[2] = false;  // condition 3 = logic condition index 2
    update();
    EXPECT_FLOAT_EQ(0.2f, servo(0));
}

TEST_F(MixerTest, SpeedLimitsTheRuleSlew)
{
    clearRules();
    // 1200 * dt / speed per update: 1200 * 0.001 / 120 = 0.01
    rule(0, MIXER_OP_SET, MIXER_IN_STABILIZED_ROLL, mixerServoOutputIndex(0), 1000)->speed = 120;

    pidOut[0] = 0.5f;
    update();
    EXPECT_NEAR(0.01f, servo(0), 1e-5f);
    for (int i = 0; i < 9; i++) {
        update();
    }
    EXPECT_NEAR(0.1f, servo(0), 1e-5f);
    for (int i = 0; i < 100; i++) {
        update();
    }
    EXPECT_FLOAT_EQ(0.5f, servo(0));
}

TEST_F(MixerTest, InputUsedFollowsTheRules)
{
    EXPECT_TRUE(mixerInputUsed(MIXER_IN_STABILIZED_ROLL));
    EXPECT_FALSE(mixerInputUsed(MIXER_IN_STABILIZED_TV_ROLL));
    EXPECT_FALSE(tvPidAxisDriven(0));

    rule(7, MIXER_OP_ADD, MIXER_IN_STABILIZED_TV_ROLL, mixerServoOutputIndex(6), 1000);
    EXPECT_TRUE(tvPidAxisDriven(0));
}


/** Overrides (bench setup) **/

TEST_F(MixerTest, OverrideOnlyWhileDisarmed)
{
    pidOut[0] = 0.7f;
    mixerSetOverride(MIXER_IN_STABILIZED_ROLL, 300);
    EXPECT_TRUE(isMixerOverrideActive());
    update();
    EXPECT_FLOAT_EQ(0.3f, servo(0));

    armingFlags = ARMED;
    update();
    EXPECT_FLOAT_EQ(0.7f, servo(0));

    armingFlags = 0;
    mixerSetOverride(MIXER_IN_STABILIZED_ROLL, MIXER_OVERRIDE_OFF);
    EXPECT_FALSE(isMixerOverrideActive());
    update();
    EXPECT_FLOAT_EQ(0.7f, servo(0));
}

TEST_F(MixerTest, TimedOverrideLapses)
{
    mixerSetOverrideTimed(MIXER_IN_STABILIZED_PITCH, -400, 1000);
    nowMs += 999;
    update();
    EXPECT_FLOAT_EQ(-0.4f, servo(2));
    EXPECT_TRUE(isMixerOverrideActive());

    nowMs += 1;
    update();
    EXPECT_FLOAT_EQ(0.0f, servo(2));
    EXPECT_FALSE(isMixerOverrideActive());
    EXPECT_EQ(MIXER_OVERRIDE_OFF, mixerGetOverride(MIXER_IN_STABILIZED_PITCH));
}

TEST_F(MixerTest, PassthroughOverrideFollowsTheStick)
{
    // 120 % of the stick, so the end points can be seen; yaw keeps setpoint.c's reversal
    mixerSetOverride(MIXER_IN_STABILIZED_ROLL, MIXER_OVERRIDE_PASSTHROUGH);
    mixerSetOverride(MIXER_IN_STABILIZED_YAW, MIXER_OVERRIDE_PASSTHROUGH);
    rcDeflection[ROLL] = 0.5f;
    rcDeflection[YAW] = 0.5f;
    pidOut[0] = 0.9f;
    update();
    EXPECT_FLOAT_EQ(0.6f, servo(0));
    EXPECT_FLOAT_EQ(-0.6f, servo(3));

    rcDeflection[ROLL] = -1.0f;
    update();
    EXPECT_FLOAT_EQ(-1.0f, servo(0));   // 120 % is clipped at the input limit
}

TEST_F(MixerTest, WiggleOnlyWhileDisarmed)
{
    wiggling = true;
    wiggleAxis[0] = 0.25f;
    pidOut[0] = 0.5f;
    update();
    EXPECT_FLOAT_EQ(0.25f, servo(0));

    armingFlags = ARMED;
    update();
    EXPECT_FLOAT_EQ(0.5f, servo(0));
}


/** PASSTHROUGH and MANUAL modes **/

TEST_F(MixerTest, PassthroughModeUsesRawRcChannels)
{
    armingFlags = ARMED;
    passthroughMode = true;
    pidOut[0] = 0.9f;
    tvPidOut[0] = 0.7f;
    setRcChannel(ROLL, 0.5f);
    setRcChannel(PITCH, -0.25f);
    setRcChannel(YAW, 0.2f);
    rule(7, MIXER_OP_SET, MIXER_IN_STABILIZED_TV_ROLL, mixerServoOutputIndex(6), 1000);
    update();

    EXPECT_TRUE(mixerStabilizationBypassed());
    EXPECT_FLOAT_EQ(0.5f, servo(0));
    EXPECT_FLOAT_EQ(-0.25f, servo(2));
    EXPECT_FLOAT_EQ(-0.2f, servo(3));   // yaw reversed like the stabilized path
    EXPECT_FLOAT_EQ(0.0f, servo(6));    // thrust vector held neutral
}

TEST_F(MixerTest, ManualModeUsesTheRatesSetpoint)
{
    armingFlags = ARMED;
    manualMode = true;
    pidOut[0] = 0.9f;
    manualDeflection[0] = 0.4f;
    manualDeflection[2] = -0.3f;
    update();
    EXPECT_FLOAT_EQ(0.4f, servo(0));
    EXPECT_FLOAT_EQ(-0.3f, servo(3));

    // PASSTHROUGH wins when both are on
    passthroughMode = true;
    setRcChannel(ROLL, -0.1f);
    update();
    EXPECT_FLOAT_EQ(-0.1f, servo(0));
}

TEST_F(MixerTest, FailsafeTakesOverFromPassthroughAndThrottle)
{
    // During failsafe the self-levelling PID output flies, whatever the switches say,
    // and the throttle is failsafe_throttle (motor off by default)
    armingFlags = ARMED;
    passthroughMode = true;
    setRcChannel(ROLL, 0.8f);
    pidOut[0] = -0.2f;
    throttle = 0.8f;
    failsafeActive = true;
    failsafeThrottle = 0.0f;
    update();

    EXPECT_FALSE(mixerStabilizationBypassed());
    EXPECT_FLOAT_EQ(-0.2f, servo(0));
    EXPECT_FLOAT_EQ(0.0f, motor(0));
}

TEST_F(MixerTest, BenchOverrideWinsOverTheModeSwitch)
{
    // A setup tool holding an axis must keep it, or the radio moves the surface
    passthroughMode = true;
    setRcChannel(ROLL, 0.8f);
    mixerSetOverride(MIXER_IN_STABILIZED_ROLL, 200);
    update();
    EXPECT_FLOAT_EQ(0.2f, servo(0));

    // Armed, the override no longer counts
    armingFlags = ARMED;
    update();
    EXPECT_FLOAT_EQ(0.8f, servo(0));
}


/** Saturation map (servo travel limits -> PID anti-windup) **/

TEST_F(MixerTest, ServoLimitSaturatesTheInputsFeedingIt)
{
    mixerSaturateServoOutput(0);
    EXPECT_TRUE(pidAxisSaturated(0));
    EXPECT_FALSE(pidAxisSaturated(1));

    mixerSaturateMotorOutput(0);
    EXPECT_TRUE(mixerSaturated(MIXER_IN_STABILIZED_THROTTLE));
}

TEST_F(MixerTest, SaturationMapFollowsRuleEdits)
{
    // Rewire S1 to pitch and add roll on top: a rule write rebuilds the map
    rule(0, MIXER_OP_SET, MIXER_IN_STABILIZED_PITCH, mixerServoOutputIndex(0), 1000);
    rule(5, MIXER_OP_ADD, MIXER_IN_STABILIZED_YAW, mixerServoOutputIndex(0), 1000);
    mixerUpdateMapping();

    mixerSaturateServoOutput(0);
    EXPECT_FALSE(pidAxisSaturated(0));
    EXPECT_TRUE(pidAxisSaturated(1));
    EXPECT_TRUE(pidAxisSaturated(2));
}


/** Role weights (live-tuned through RC adjustments) **/

TEST_F(MixerTest, RoleWeightKeepsTheConfiguredPolarity)
{
    // A flap compensation rule set to Reverse
    mixerRule_t *flap = rule(5, MIXER_OP_ADD, MIXER_IN_RC_CHANNEL_AUX1, mixerServoOutputIndex(2), -400);
    flap->role = MIXER_RULE_ROLE_FLAP_COMPENSATION;

    EXPECT_EQ(400, get_ADJUSTMENT_FLAP_COMPENSATION_GAIN());

    set_ADJUSTMENT_FLAP_COMPENSATION_GAIN(250);
    EXPECT_EQ(-250, flap->weight);
    EXPECT_EQ(-250, flap->weightNeg);

    // Through zero and back: still reversed
    set_ADJUSTMENT_FLAP_COMPENSATION_GAIN(0);
    set_ADJUSTMENT_FLAP_COMPENSATION_GAIN(300);
    EXPECT_EQ(-300, flap->weight);

    // A negative value flips it
    set_ADJUSTMENT_FLAP_COMPENSATION_GAIN(-100);
    EXPECT_EQ(100, flap->weight);
    EXPECT_EQ(-100, get_ADJUSTMENT_FLAP_COMPENSATION_GAIN());
}

TEST_F(MixerTest, DifferentialThrustPairMovesTogether)
{
    mixerRule_t *left = rule(5, MIXER_OP_ADD, MIXER_IN_STABILIZED_YAW, MIXER_MOTOR_OFFSET + 0, 500);
    mixerRule_t *right = rule(6, MIXER_OP_ADD, MIXER_IN_STABILIZED_YAW, MIXER_MOTOR_OFFSET + 1, -500);
    left->role = right->role = MIXER_RULE_ROLE_DIFFERENTIAL_THRUST_YAW;

    EXPECT_EQ(500, get_ADJUSTMENT_DIFF_THRUST_YAW_GAIN());

    set_ADJUSTMENT_DIFF_THRUST_YAW_GAIN(200);
    EXPECT_EQ(200, left->weight);
    EXPECT_EQ(-200, right->weight);

    set_ADJUSTMENT_DIFF_THRUST_YAW_GAIN(-200);
    EXPECT_EQ(-200, left->weight);
    EXPECT_EQ(200, right->weight);

    // No rule with the role: reads 0, writes nothing
    left->oper = right->oper = MIXER_OP_NUL;
    EXPECT_EQ(0, get_ADJUSTMENT_DIFF_THRUST_YAW_GAIN());
}


/** Configuration check **/

TEST_F(MixerTest, ValidateClampsRulesAndClearsUnusedOnes)
{
    mixerRule_t *r = mixerRulesMutable(5);
    r->oper = 9;
    r->input = 200;
    r->output = 250;
    r->weight = 30000;
    r->weightNeg = -30000;
    r->offset = 5000;
    r->role = 50;

    mixerRule_t *unused = mixerRulesMutable(6);
    unused->oper = MIXER_OP_NUL;
    unused->input = 3;
    unused->weight = 700;

    validateAndFixMixerConfig();

    EXPECT_EQ(MIXER_OP_COUNT - 1, r->oper);
    EXPECT_EQ(MIXER_INPUT_COUNT - 1, r->input);
    EXPECT_EQ(MIXER_OUTPUT_COUNT - 1, r->output);
    EXPECT_EQ(MIXER_WEIGHT_MAX, r->weight);
    EXPECT_EQ(MIXER_WEIGHT_MIN, r->weightNeg);
    EXPECT_EQ(MIXER_INPUT_MAX, r->offset);
    EXPECT_EQ(MIXER_RULE_ROLE_COUNT - 1, r->role);

    EXPECT_EQ(0, unused->input);
    EXPECT_EQ(0, unused->weight);

    // The defaults are untouched
    EXPECT_EQ(MIXER_OP_SET, mixerRules(0)->oper);
    EXPECT_EQ(1000, mixerRules(0)->weight);
}


/** Bidirectional (4D) throttle **/

class MixerReverseFlightTest : public MixerTest {
  protected:
    void SetUp() override
    {
        MixerTest::SetUp();
        reverseFlightConfig_t config = {};
        config.throttle_mode = THROTTLE_MODE_BIDIRECTIONAL;
        config.throttle_deadband = 40;
        config.throttle_reverse_hysteresis = 50;
        config.throttle_reverse_limit = 100;
        config.reverse_motor_time = 80;
        config.reverse_time_constant = 400;
        config.reverse_fade = 15;
        reverseFlightInit(&config);
        armingFlags = ARMED;
        motorConfigMutable()->dev.motorControlMode[0] = MOTOR_CONTROL_BIDIR;
        motorConfigMutable()->dev.motorControlMode[1] = MOTOR_CONTROL_BIDIR;
    }
    // Armed and airborne with this thrust command, long enough to settle
    void fly(float thrust)
    {
        throttle = thrust;
        for (int i = 0; i < 3000; i++) {
            reverseFlightUpdate(thrust, true, true, 0.001f);
        }
        update();
    }
};

TEST_F(MixerReverseFlightTest, ThrottleIsSigned)
{
    fly(0.6f);
    EXPECT_FLOAT_EQ(0.6f, motor(0));
    fly(-0.6f);
    EXPECT_FLOAT_EQ(-0.6f, motor(0));
    EXPECT_FALSE(mixerSaturated(MIXER_IN_STABILIZED_THROTTLE));
    fly(0);
    EXPECT_FLOAT_EQ(0.0f, motor(0));
}

TEST_F(MixerReverseFlightTest, DifferentialThrustStaysOnTheSideOfTheThrottle)
{
    rule(6, MIXER_OP_SET, MIXER_IN_STABILIZED_THROTTLE, MIXER_MOTOR_OFFSET + 0, 1000);
    rule(7, MIXER_OP_ADD, MIXER_IN_STABILIZED_YAW, MIXER_MOTOR_OFFSET + 0, 1000);
    rule(8, MIXER_OP_SET, MIXER_IN_STABILIZED_THROTTLE, MIXER_MOTOR_OFFSET + 1, 1000);
    rule(9, MIXER_OP_ADD, MIXER_IN_STABILIZED_YAW, MIXER_MOTOR_OFFSET + 1, -1000);
    mixerUpdateMapping();
    pidOut[2] = 0.3f;

    fly(-0.5f);
    EXPECT_FLOAT_EQ(-0.2f, motor(0));
    EXPECT_FLOAT_EQ(-0.8f, motor(1));
    fly(-0.2f);
    EXPECT_FLOAT_EQ(0.0f, motor(0));    // not through zero into forward
    EXPECT_FLOAT_EQ(-0.5f, motor(1));
    EXPECT_TRUE(pidAxisSaturated(2));
    fly(0);
    EXPECT_FLOAT_EQ(0.0f, motor(0));    // stopped with the throttle, whatever yaw asks for
    EXPECT_FLOAT_EQ(0.0f, motor(1));
}

// The gimbal is the main control near the hover, so MANUAL drives it from the stick
TEST_F(MixerReverseFlightTest, ManualDrivesTheGimbal)
{
    rule(7, MIXER_OP_SET, MIXER_IN_STABILIZED_TV_PITCH, mixerServoOutputIndex(6), 1000);
    manualMode = true;
    thrustVectorMode = true;
    manualDeflection[1] = 0.4f;
    tvManualDeflection[1] = 0.3f;
    tvPidOut[1] = 0.9f;

    for (float thrust : { 0.5f, -0.5f }) {
        fly(thrust);
        EXPECT_TRUE(mixerVectorBypassed());
        EXPECT_FLOAT_EQ(0.4f, servo(2));    // the same way in both directions
        EXPECT_FLOAT_EQ(0.3f, servo(6));
    }

    passthroughMode = true;
    update();
    EXPECT_FLOAT_EQ(0.0f, servo(6));
}

// With normal throttle MANUAL leaves the gimbal to the TV loop
TEST_F(MixerTest, ManualKeepsTheThrustVectorLoopWithNormalThrottle)
{
    armingFlags = ARMED;
    manualMode = true;
    thrustVectorMode = true;
    rule(7, MIXER_OP_SET, MIXER_IN_STABILIZED_TV_PITCH, mixerServoOutputIndex(6), 1000);
    tvManualDeflection[1] = 0.3f;
    tvPidOut[1] = 0.9f;
    update();
    EXPECT_FALSE(mixerVectorBypassed());
    EXPECT_FLOAT_EQ(0.9f, servo(6));
}
