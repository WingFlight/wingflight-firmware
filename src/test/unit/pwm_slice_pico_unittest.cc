/*
 * This file is part of Wingflight.
 *
 * Wingflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Wingflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <math.h>
#include <stdint.h>
#include <stdbool.h>

extern "C" {
#include "platform.h"
#include "drivers/pwm_slice_pico.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static const uint32_t CLOCK = 150000000;

class PwmSlicePicoTest : public ::testing::Test {
protected:
    void SetUp() override { picoPwmSliceReleaseAll(); }
};

// Every servo and motor rate has to fit the 16 bit counter, be accurate, and
// hold the longest servo pulse
TEST_F(PwmSlicePicoTest, TimingFitsAndIsAccurate)
{
    for (uint32_t clock : { CLOCK, 200000000u, 300000000u }) {
        for (uint32_t rate = 25; rate <= 4000; rate++) {
            const picoPwmTiming_t t = picoPwmTimingForRate(clock, rate);

            ASSERT_GE(t.clkdiv, 1) << rate;
            ASSERT_LE(t.clkdiv, 255) << rate;
            ASSERT_LE(t.wrap, PICO_PWM_TOP_MAX) << rate;

            const double actual = (double)clock / t.clkdiv / (t.wrap + 1);
            ASSERT_NEAR(actual, rate, rate * 0.001) << rate;
            ASSERT_NEAR(t.ticksPerUs, clock / 1e6 / t.clkdiv, 1e-3) << rate;
        }
    }
}

TEST_F(PwmSlicePicoTest, TimingUsesTheFinestDivider)
{
    // 150 MHz / 333 Hz = 450450 ticks: 6 * 65535 is too short, 7 fits
    EXPECT_EQ(7, picoPwmTimingForRate(CLOCK, 333).clkdiv);
    // 150 MHz / 50 Hz = 3000000 ticks
    EXPECT_EQ(46, picoPwmTimingForRate(CLOCK, 50).clkdiv);
    EXPECT_EQ(1, picoPwmTimingForRate(CLOCK, 4000).clkdiv);
    // Exactly one full counter
    EXPECT_EQ(1, picoPwmTimingForRate(65535 * 100, 100).clkdiv);
    EXPECT_EQ(PICO_PWM_TOP_MAX, picoPwmTimingForRate(65535 * 100, 100).wrap);
}

TEST_F(PwmSlicePicoTest, TimingSurvivesImpossibleRates)
{
    EXPECT_EQ(255, picoPwmTimingForRate(CLOCK, 0).clkdiv);
    EXPECT_EQ(PICO_PWM_TOP_MAX, picoPwmTimingForRate(CLOCK, 0).wrap);
    EXPECT_EQ(0, picoPwmTimingForRate(CLOCK, 2 * CLOCK).wrap);
}

TEST_F(PwmSlicePicoTest, PulseLevel)
{
    const picoPwmTiming_t t = picoPwmTimingForRate(CLOCK, 50);

    for (float us = 750; us <= 2250; us += 0.5f) {
        const uint16_t level = picoPwmPulseLevel(&t, us);
        ASSERT_NEAR(level / t.ticksPerUs, us, 0.5f / t.ticksPerUs + 0.01f);
    }
}

TEST_F(PwmSlicePicoTest, PulseLevelIsLimited)
{
    const picoPwmTiming_t t = picoPwmTimingForRate(CLOCK, 333);

    EXPECT_EQ(0, picoPwmPulseLevel(&t, 0));
    EXPECT_EQ(0, picoPwmPulseLevel(&t, -100));
    EXPECT_EQ(0, picoPwmPulseLevel(&t, NAN));
    EXPECT_EQ(PICO_PWM_TOP_MAX, picoPwmPulseLevel(&t, 1e6f));
}

TEST_F(PwmSlicePicoTest, TwoChannelsShareASliceAtTheSameRate)
{
    EXPECT_EQ(PICO_PWM_CLAIM_FIRST, picoPwmSliceClaim(3, PICO_PWM_CHANNEL_A, 7, 64349));
    EXPECT_EQ(PICO_PWM_CLAIM_SHARED, picoPwmSliceClaim(3, PICO_PWM_CHANNEL_B, 7, 64349));
}

// GPIO n and n + 16 are the same slice and channel
TEST_F(PwmSlicePicoTest, AChannelIsOnlyClaimedOnce)
{
    EXPECT_EQ(PICO_PWM_CLAIM_FIRST, picoPwmSliceClaim(0, PICO_PWM_CHANNEL_A, 7, 64349));
    EXPECT_EQ(PICO_PWM_CLAIM_REFUSED, picoPwmSliceClaim(0, PICO_PWM_CHANNEL_A, 7, 64349));
    // The refused claim must not have taken anything
    EXPECT_EQ(PICO_PWM_CLAIM_SHARED, picoPwmSliceClaim(0, PICO_PWM_CHANNEL_B, 7, 64349));
}

// A servo may not retune the slice of a motor
TEST_F(PwmSlicePicoTest, AnotherRateIsRefused)
{
    EXPECT_EQ(PICO_PWM_CLAIM_FIRST, picoPwmSliceClaim(5, PICO_PWM_CHANNEL_A, 7, 64349));
    EXPECT_EQ(PICO_PWM_CLAIM_REFUSED, picoPwmSliceClaim(5, PICO_PWM_CHANNEL_B, 46, 64349));
    EXPECT_EQ(PICO_PWM_CLAIM_REFUSED, picoPwmSliceClaim(5, PICO_PWM_CHANNEL_B, 7, 1000));
    EXPECT_EQ(PICO_PWM_CLAIM_SHARED, picoPwmSliceClaim(5, PICO_PWM_CHANNEL_B, 7, 64349));
}

// The beeper stops its counter, the gyro clock must never stop
TEST_F(PwmSlicePicoTest, AWholeSliceIsExclusive)
{
    EXPECT_EQ(PICO_PWM_CLAIM_FIRST, picoPwmSliceClaim(2, PICO_PWM_SLICE_ALL, 1, 4687));
    EXPECT_EQ(PICO_PWM_CLAIM_REFUSED, picoPwmSliceClaim(2, PICO_PWM_CHANNEL_A, 1, 4687));
    EXPECT_EQ(PICO_PWM_CLAIM_REFUSED, picoPwmSliceClaim(2, PICO_PWM_CHANNEL_B, 1, 4687));

    EXPECT_EQ(PICO_PWM_CLAIM_FIRST, picoPwmSliceClaim(4, PICO_PWM_CHANNEL_B, 1, 4687));
    EXPECT_EQ(PICO_PWM_CLAIM_REFUSED, picoPwmSliceClaim(4, PICO_PWM_SLICE_ALL, 1, 4687));
}

TEST_F(PwmSlicePicoTest, InvalidClaims)
{
    EXPECT_EQ(PICO_PWM_CLAIM_FIRST, picoPwmSliceClaim(PICO_PWM_SLICE_COUNT - 1, PICO_PWM_CHANNEL_A, 1, 1));
    EXPECT_EQ(PICO_PWM_CLAIM_REFUSED, picoPwmSliceClaim(PICO_PWM_SLICE_COUNT, PICO_PWM_CHANNEL_A, 1, 1));
    EXPECT_EQ(PICO_PWM_CLAIM_REFUSED, picoPwmSliceClaim(0, 0, 1, 1));
}
