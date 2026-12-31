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

#include <cmath>
#include <deque>

#include "gtest/gtest.h"

extern "C" {
#include "flight/tune_advisor.h"
}

// Simulated airframe on one axis: rate = turn x stick, delay samples later, capped at maxRate.
// The other axes stay at zero.
class TuneAdvisorTest : public ::testing::Test {
protected:
    float turn = 300.0f;        // deg/s at full stick
    int delay = 0;
    float maxRate = 10000.0f;
    std::deque<float> pipe;

    void SetUp() override
    {
        tuneAdvisorReset();
        pipe.clear();
    }

    tuneAdvisorSample_t sample(float stick, float throttle = 0.5f, bool valid = true)
    {
        pipe.push_back(stick);
        float delayed = 0;
        if ((int)pipe.size() > delay) {
            delayed = pipe.front();
            pipe.pop_front();
        }
        float rate = turn * delayed;
        const bool saturated = fabsf(rate) > maxRate;
        if (saturated)
            rate = copysignf(maxRate, rate);

        tuneAdvisorSample_t s = {};
        s.valid = valid;
        s.throttle = throttle;
        s.stick[FD_ROLL] = stick;
        s.throwOut[FD_ROLL] = 0.4f * stick;
        s.gyro[FD_ROLL] = rate;
        s.damping[FD_ROLL] = -0.0004f * rate;
        s.saturated[FD_ROLL] = saturated;
        return s;
    }

    // The stick moving all the time over most of its travel, `seconds` long
    void flyRolls(float seconds, float throttle = 0.5f, bool valid = true)
    {
        const int n = seconds * TA_SAMPLE_HZ;
        for (int i = 0; i < n; i++) {
            const float t = (float)i / TA_SAMPLE_HZ;
            const float stick = 0.4f * sinf(2.0f * (float)M_PI * 0.7f * t) + 0.45f * sinf(2.0f * (float)M_PI * 0.23f * t);
            tuneAdvisorSample_t s = sample(stick, throttle, valid);
            tuneAdvisorProcessSample(&s);
        }
    }

    void feed(float stick, float gyro, int samples, float damping = 0, bool capped = false, float throttle = 0.5f)
    {
        for (int i = 0; i < samples; i++) {
            tuneAdvisorSample_t s = {};
            s.valid = true;
            s.throttle = throttle;
            s.stick[FD_ROLL] = stick;
            s.gyro[FD_ROLL] = gyro;
            s.damping[FD_ROLL] = damping;
            s.capped[FD_ROLL] = capped;
            tuneAdvisorProcessSample(&s);
        }
    }

    // Stick held at `stick`, the rate swinging around `mean`. decay: amplitude left after a second
    void swing(float seconds, float hz, float amplitude, float stick = 0, float mean = 0,
               float decay = 1.0f, float throttle = 0.5f, float gain = 0.0007f)
    {
        const int n = seconds * TA_SAMPLE_HZ;
        for (int i = 0; i < n; i++) {
            const float t = (float)i / TA_SAMPLE_HZ;
            const float gyro = mean + amplitude * powf(decay, t) * sinf(2.0f * (float)M_PI * hz * t);
            feed(stick, gyro, 1, -gain * gyro, false, throttle);
        }
    }

    tuneAdvisorAxis_t roll()
    {
        tuneAdvisorAxis_t a;
        tuneAdvisorGetAxis(FD_ROLL, &a);
        return a;
    }

    uint32_t wobble()
    {
        const tuneAdvisorAxis_t a = roll();
        return a.wobble[0].wobble + a.wobble[1].wobble + a.wobble[2].wobble;
    }

    uint32_t steady()
    {
        const tuneAdvisorAxis_t a = roll();
        return a.wobble[0].steady + a.wobble[1].steady + a.wobble[2].steady;
    }
};

TEST_F(TuneAdvisorTest, TurnRateAtFullStickIsFound)
{
    flyRolls(60);

    const tuneAdvisorAxis_t a = roll();
    EXPECT_GT(a.turnCount, 1000u);
    EXPECT_NEAR(300.0f, a.turnRate, 3.0f);
    EXPECT_NEAR(1.0f, a.turnCorr, 0.01f);
    EXPECT_EQ(0, a.turnLagMs);
}

TEST_F(TuneAdvisorTest, TurnRateIsFoundThroughTheDelay)
{
    turn = 420.0f;
    delay = 11;     // 110 ms, the first log's roll delay

    flyRolls(60);

    const tuneAdvisorAxis_t a = roll();
    EXPECT_NEAR(420.0f, a.turnRate, 8.0f);
    EXPECT_GT(a.turnCorr, 0.99f);
    EXPECT_EQ(110, a.turnLagMs);
}

TEST_F(TuneAdvisorTest, SaturatedSamplesDoNotPullTheTurnDown)
{
    maxRate = 120.0f;

    flyRolls(60);

    EXPECT_NEAR(300.0f, roll().turnRate, 6.0f);
}

TEST_F(TuneAdvisorTest, StickLossIsTheShareTheGyroTakes)
{
    // 300 deg/s x 0.0004 against a throw of 0.4
    flyRolls(60);
    EXPECT_NEAR(0.3f, roll().stickLoss, 0.01f);
}

TEST_F(TuneAdvisorTest, DampingWithTheStickIsNoLoss)
{
    feed(0, 50, 20);
    feed(0.5f, 150, 200, 0.05f);    // helps the turn

    EXPECT_FLOAT_EQ(0, roll().stickLoss);
}

TEST_F(TuneAdvisorTest, InvalidFlightIsIgnored)
{
    flyRolls(30, 0.5f, false);

    EXPECT_EQ(0u, roll().turnCount);
    EXPECT_EQ(0u, steady());
    EXPECT_EQ(0u, tuneAdvisorGetValidSamples());
}

TEST_F(TuneAdvisorTest, GroundStickChecksAreIgnored)
{
    // Armed and "valid", stick moving, but the aircraft has not rotated yet
    turn = 0.0f;
    flyRolls(30);

    EXPECT_EQ(0u, roll().turnCount);
    EXPECT_EQ(0u, tuneAdvisorGetValidSamples());

    // Landed: the turn data stops soon, all of it after TA_STEADY_HOLD
    feed(0, 50, 1);
    flyRolls(60);
    EXPECT_LT(roll().turnCount, (uint32_t)(TA_MOTION_HOLD + 50));
    EXPECT_LE(tuneAdvisorGetValidSamples(), (uint32_t)(TA_STEADY_HOLD + 1));
}

TEST_F(TuneAdvisorTest, ReleaseReboundIsMeasured)
{
    feed(0, 50, 20);                    // flying
    feed(0.5f, 180, 40);                // roll right
    feed(0, 60, 5, -0.02f);             // released, still rolling; the gyro brakes a little
    feed(0, -45, 10, 0.01f);            // rebound of 25% of the peak
    feed(0, 0, 80);                     // settled

    const tuneAdvisorAxis_t a = roll();
    EXPECT_EQ(1, a.releases);
    EXPECT_EQ(1, a.bigRebounds);
    EXPECT_EQ(0, a.cappedStops);
    EXPECT_NEAR(0.25f, a.meanRebound, 0.01f);
    EXPECT_NEAR(0.02f, a.meanCounter, 0.001f);
}

TEST_F(TuneAdvisorTest, StopsAtTheGyroAuthorityCapAreCounted)
{
    for (int i = 0; i < 3; i++) {
        feed(0, 50, 20);
        feed(0.5f, 180, 40);
        feed(0, 60, (i == 0) ? 1 : 10, -0.05f, true);   // the first one only touches the cap
        feed(0, 0, 80);
    }

    const tuneAdvisorAxis_t a = roll();
    EXPECT_EQ(3, a.releases);
    EXPECT_EQ(2, a.cappedStops);
}

TEST_F(TuneAdvisorTest, LeftRollReboundHasTheSameSign)
{
    feed(0, 50, 20);
    feed(-0.5f, -150, 40);
    feed(0, 15, 100);                   // 10% rebound to the right

    const tuneAdvisorAxis_t a = roll();
    EXPECT_EQ(1, a.releases);
    EXPECT_EQ(0, a.bigRebounds);
    EXPECT_NEAR(0.10f, a.meanRebound, 0.01f);
}

TEST_F(TuneAdvisorTest, QuickReversalIsNotARelease)
{
    feed(0, 50, 20);
    feed(0.5f, 180, 40);
    feed(0, 60, 5);                     // centred for only 50 ms
    feed(-0.5f, -180, 40);

    EXPECT_EQ(0, roll().releases);
}

TEST_F(TuneAdvisorTest, SmallInputsAreNotReleases)
{
    feed(0, 50, 20);
    feed(0.1f, 70, 40);
    feed(0, -20, 80);

    EXPECT_EQ(0, roll().releases);
}

TEST_F(TuneAdvisorTest, WobbleIsCountedWithItsFrequency)
{
    feed(0, 50, 1);
    swing(20, 5, 25);

    EXPECT_NEAR(1950, steady(), 5);
    EXPECT_GT(wobble(), 0.9f * steady());
    EXPECT_LE(wobble(), steady());
    EXPECT_NEAR(5.0f, roll().wobbleHz, 0.2f);
}

TEST_F(TuneAdvisorTest, WobbleInASteadyRollIsCounted)
{
    feed(0.5f, 150, 200);
    swing(20, 4, 25, 0.5f, 150);

    EXPECT_GT(wobble(), 1500u);
    EXPECT_NEAR(4.0f, roll().wobbleHz, 0.3f);
}

TEST_F(TuneAdvisorTest, SmoothFlightHasNoWobble)
{
    feed(0, 50, 1);
    feed(0, 3, 2000);

    EXPECT_NEAR(1950, steady(), 5);
    EXPECT_EQ(0u, wobble());
}

TEST_F(TuneAdvisorTest, ASwingThatDiesOutIsNoWobble)
{
    // After an input or a gust
    for (int i = 0; i < 10; i++) {
        feed(0.3f, 100, 5);
        swing(2, 4, 100, 0, 0, 0.01f);
    }

    EXPECT_GT(steady(), 1000u);
    EXPECT_EQ(0u, wobble());
}

TEST_F(TuneAdvisorTest, SlowAndFastSwingsAreNoWobble)
{
    feed(0, 50, 1);
    swing(10, 1, 30);       // the airframe's own sway
    swing(10, 25, 30);      // vibration

    EXPECT_EQ(0u, wobble());
}

TEST_F(TuneAdvisorTest, SwingsTheGyroHasNoPartInAreNoWobble)
{
    feed(0, 50, 1);
    swing(20, 5, 25, 0, 0, 1.0f, 0.5f, 0.0001f);

    EXPECT_EQ(0u, wobble());
}

TEST_F(TuneAdvisorTest, GustsAreRarelyTakenForWobble)
{
    // Random rates with the bandwidth of an airframe
    uint32_t seed = 1;
    float lp1 = 0, lp2 = 0;
    feed(0, 50, 1);
    for (int i = 0; i < 60000; i++) {
        seed = seed * 1664525u + 1013904223u;
        const float noise = ((seed >> 16) / 32768.0f - 1.0f) * 300.0f;
        lp1 += (noise - lp1) * 0.15f;
        lp2 += (lp1 - lp2) * 0.15f;
        feed(0, lp2, 1, -0.0007f * lp2);
    }

    EXPECT_GT(steady(), 5000u);
    EXPECT_LT(wobble(), 0.03f * steady());
}

TEST_F(TuneAdvisorTest, NothingIsSteadyWhileTheStickMoves)
{
    flyRolls(30);

    EXPECT_LT(steady(), 100u);
    EXPECT_EQ(0u, wobble());
}

TEST_F(TuneAdvisorTest, WobbleIsSplitByThrottle)
{
    feed(0, 50, 1);
    feed(0, 0, 1000, 0, false, 0.1f);
    swing(10, 5, 25, 0, 0, 1.0f, 0.8f);

    const tuneAdvisorAxis_t a = roll();
    EXPECT_GT(a.wobble[TA_THR_BAND_LOW].steady, 900u);
    EXPECT_EQ(0u, a.wobble[TA_THR_BAND_LOW].wobble);
    EXPECT_GT(a.wobble[TA_THR_BAND_HIGH].wobble, 900u);
    EXPECT_EQ(0u, a.wobble[TA_THR_BAND_MID].steady);
}

TEST_F(TuneAdvisorTest, ResetClearsEverything)
{
    flyRolls(10);
    tuneAdvisorReset();

    EXPECT_EQ(0u, roll().turnCount);
    EXPECT_EQ(0u, tuneAdvisorGetValidSamples());
}

// PID profile, its values, rate profile, its values
static tuneAdvisorTune_t tune(uint8_t pidProfile, uint32_t pidHash, uint8_t rateProfile, uint32_t rateHash)
{
    tuneAdvisorTune_t t = {};
    t.pidProfile = pidProfile;
    t.pidHash = pidHash;
    t.rateProfile = rateProfile;
    t.rateHash = rateHash;
    return t;
}

static int reportedPidProfile(void)
{
    tuneAdvisorTune_t t;
    return tuneAdvisorGetTune(&t) ? t.pidProfile : -1;
}

TEST_F(TuneAdvisorTest, LandingOnAnotherProfileKeepsTheFlight)
{
    const tuneAdvisorTune_t normal = tune(0, 10, 0, 100);
    const tuneAdvisorTune_t idleUp = tune(1, 11, 1, 101);

    tuneAdvisorStartFlight();
    tuneAdvisorSetTune(&normal);
    EXPECT_EQ(-1, reportedPidProfile());

    EXPECT_TRUE(tuneAdvisorSetTune(&idleUp));
    EXPECT_FALSE(tuneAdvisorSetTune(&idleUp));
    turn = 390.0f;
    flyRolls(60);
    const tuneAdvisorAxis_t flown = roll();
    const uint32_t seconds = tuneAdvisorGetValidSamples();

    // Back to normal, and a short hover with the other response
    tuneAdvisorSetTune(&normal);
    turn = 210.0f;
    flyRolls(5);

    EXPECT_EQ(1, reportedPidProfile());
    EXPECT_EQ(seconds, tuneAdvisorGetValidSamples());
    EXPECT_EQ(flown.turnCount, roll().turnCount);
    EXPECT_FLOAT_EQ(flown.turnRate, roll().turnRate);
}

TEST_F(TuneAdvisorTest, SwitchingBackContinuesTheSameStatistics)
{
    const tuneAdvisorTune_t a = tune(0, 10, 0, 100);
    const tuneAdvisorTune_t b = tune(1, 11, 0, 100);

    tuneAdvisorSetTune(&a);
    flyRolls(20);
    const uint32_t first = tuneAdvisorGetValidSamples();

    tuneAdvisorSetTune(&b);
    flyRolls(10);
    tuneAdvisorSetTune(&a);
    flyRolls(20);

    EXPECT_EQ(0, reportedPidProfile());
    // The first samples, before the body moved, did not count
    EXPECT_NEAR(2.0f * first, tuneAdvisorGetValidSamples(), 20);
}

TEST_F(TuneAdvisorTest, TheProfileFlownMostIsReported)
{
    const tuneAdvisorTune_t a = tune(0, 10, 0, 100);
    const tuneAdvisorTune_t b = tune(1, 11, 0, 100);
    const tuneAdvisorTune_t c = tune(2, 12, 0, 100);

    tuneAdvisorSetTune(&a);
    flyRolls(5);
    tuneAdvisorSetTune(&b);
    flyRolls(30);
    EXPECT_EQ(1, reportedPidProfile());

    // A third profile takes the place of the set with less data
    tuneAdvisorSetTune(&c);
    flyRolls(10);
    EXPECT_EQ(1, reportedPidProfile());
    flyRolls(40);
    EXPECT_EQ(2, reportedPidProfile());
}

TEST_F(TuneAdvisorTest, EditingAProfileDropsItsStatistics)
{
    const tuneAdvisorTune_t a = tune(0, 10, 0, 100);
    const tuneAdvisorTune_t b = tune(1, 11, 1, 101);

    // PID values of the active profile
    tuneAdvisorSetTune(&a);
    flyRolls(20);
    const tuneAdvisorTune_t aPid = tune(0, 20, 0, 100);
    EXPECT_TRUE(tuneAdvisorSetTune(&aPid));
    EXPECT_EQ(0u, tuneAdvisorGetValidSamples());

    // Rate values of a profile left behind: noticed on the way back to it
    flyRolls(20);
    tuneAdvisorSetTune(&b);
    EXPECT_EQ(0, reportedPidProfile());
    const tuneAdvisorTune_t aRate = tune(0, 20, 0, 200);
    tuneAdvisorSetTune(&aRate);
    EXPECT_EQ(0u, tuneAdvisorGetValidSamples());
}

TEST_F(TuneAdvisorTest, TheLastFlightDecidesWhichSetIsReported)
{
    const tuneAdvisorTune_t a = tune(0, 10, 0, 100);
    const tuneAdvisorTune_t b = tune(1, 11, 0, 100);

    tuneAdvisorStartFlight();
    tuneAdvisorSetTune(&a);
    flyRolls(60);

    // Never cleared; the next flight is shorter and on the other profile
    tuneAdvisorStartFlight();
    tuneAdvisorSetTune(&b);
    EXPECT_EQ(0, reportedPidProfile());
    flyRolls(20);
    EXPECT_EQ(1, reportedPidProfile());
}

TEST_F(TuneAdvisorTest, ClearEmptiesBothSetsAndKeepsCountingOnTheTune)
{
    const tuneAdvisorTune_t a = tune(0, 10, 0, 100);
    const tuneAdvisorTune_t b = tune(1, 11, 0, 100);

    tuneAdvisorSetTune(&a);
    flyRolls(20);
    tuneAdvisorSetTune(&b);
    flyRolls(5);

    tuneAdvisorReset();
    EXPECT_EQ(-1, reportedPidProfile());
    EXPECT_EQ(0u, tuneAdvisorGetValidSamples());

    EXPECT_FALSE(tuneAdvisorSetTune(&b));
    flyRolls(5);
    EXPECT_EQ(1, reportedPidProfile());
}

TEST_F(TuneAdvisorTest, AReleaseDoesNotCarryOverAProfileSwitch)
{
    const tuneAdvisorTune_t a = tune(0, 10, 0, 100);
    const tuneAdvisorTune_t b = tune(1, 11, 0, 100);

    tuneAdvisorSetTune(&a);
    feed(0.5f, 200, 50);
    tuneAdvisorSetTune(&b);
    feed(0, -60, 100);

    EXPECT_EQ(0, roll().releases);
}
