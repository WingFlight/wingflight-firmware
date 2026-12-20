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


#include <stdbool.h>
#include <stdint.h>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/base_mode.h"

#include "pg/base_mode.h"
#include "pg/mixer.h"
#include "pg/pg.h"

#include "rx/rx.h"

bool mockRateSwitch = false;
bool IS_RC_MODE_ACTIVE(boxId_e boxId) { return boxId == BOXRATE && mockRateSwitch; }

float rcCommand[MAX_SUPPORTED_RC_CHANNEL_COUNT];

// A confirmation beep request replaces the one before it (io/beeper.c): only the last one is heard
int beepRequests = 0;
int lastBeeps = 0;
void beeperConfirmationBeeps(uint8_t count) { beepRequests++; lastBeeps = count; }
}

// AUX1 (CH5) command for a flap position, -1..1
static void setFlap(float position) { rcCommand[4] = position * 500; }

class BaseModeTest : public ::testing::Test {
  public:
    void SetUp() override
    {
        pgResetAll();
        for (int i = 0; i < MIXER_RULE_COUNT; i++) {
            *mixerRulesMutable(i) = {};
        }
        for (int i = 0; i < MAX_SUPPORTED_RC_CHANNEL_COUNT; i++) {
            rcCommand[i] = 0;
        }
        mockRateSwitch = false;
        beepRequests = 0;
        lastBeeps = 0;
        flightModeFlags = 0;
        armingFlags = 0;
    }
    // A flap compensation rule reading AUX1 (CH5), as the setup wizard makes it
    void addFlapRule(void)
    {
        mixerRule_t *rule = mixerRulesMutable(5);
        rule->oper = MIXER_OP_ADD;
        rule->input = MIXER_IN_RC_CHANNEL_AUX1;
        rule->output = 2;
        rule->role = MIXER_RULE_ROLE_FLAP_COMPENSATION;
    }
    bool rateFlown(void)
    {
        baseModeUpdate();
        return FLIGHT_MODE(RATE_MODE);
    }
};

TEST_F(BaseModeTest, DampedUnlessRateSwitch)
{
    EXPECT_FALSE(rateFlown());
    mockRateSwitch = true;
    EXPECT_TRUE(rateFlown());
    mockRateSwitch = false;
    EXPECT_FALSE(rateFlown());
}

TEST_F(BaseModeTest, RateDefaultInvertsTheSwitch)
{
    baseModeConfigMutable()->rate_default = 1;
    EXPECT_TRUE(rateFlown());
    mockRateSwitch = true;
    EXPECT_FALSE(rateFlown());
}

TEST_F(BaseModeTest, FlapChannelFromCompensationRule)
{
    EXPECT_EQ(baseModeFlapInput(), -1);
    addFlapRule();
    EXPECT_EQ(baseModeFlapInput(), MIXER_IN_RC_CHANNEL_AUX1);

    // A rule of another role, or reading a non-RC input, doesn't count
    mixerRulesMutable(5)->role = MIXER_RULE_ROLE_NONE;
    EXPECT_EQ(baseModeFlapInput(), -1);
    mixerRulesMutable(5)->role = MIXER_RULE_ROLE_FLAP_COMPENSATION;
    mixerRulesMutable(5)->input = MIXER_IN_STABILIZED_PITCH;
    EXPECT_EQ(baseModeFlapInput(), -1);
}

TEST_F(BaseModeTest, ExplicitOrNoFlapChannel)
{
    addFlapRule();
    baseModeConfigMutable()->flap_channel = 7;
    EXPECT_EQ(baseModeFlapInput(), MIXER_IN_RC_CHANNEL_AUX3);
    baseModeConfigMutable()->flap_channel = 20;
    EXPECT_EQ(baseModeFlapInput(), MIXER_IN_RC_CHANNEL_20);
    baseModeConfigMutable()->flap_channel = FLAP_CHANNEL_NONE;
    EXPECT_EQ(baseModeFlapInput(), -1);
    EXPECT_FALSE(baseModeFlapsDeployed());
}

TEST_F(BaseModeTest, FlapsBlockRate)
{
    addFlapRule();
    mockRateSwitch = true;

    // Retracted is the switch low (-100 %) by default, threshold 10 %
    setFlap(-1.0f);
    EXPECT_TRUE(rateFlown());
    EXPECT_FALSE(baseModeRateBlocked());

    setFlap(-0.85f);
    EXPECT_FALSE(rateFlown());
    EXPECT_TRUE(baseModeRateBlocked());
    EXPECT_TRUE(baseModeRateSelected());

    // Back up: RATE again
    setFlap(-0.95f);
    EXPECT_TRUE(rateFlown());
    EXPECT_FALSE(baseModeRateBlocked());
}

TEST_F(BaseModeTest, RetractedPositionIsASetting)
{
    addFlapRule();
    mockRateSwitch = true;
    baseModeConfigMutable()->flap_retracted = 100;
    setFlap(1.0f);
    EXPECT_TRUE(rateFlown());
    setFlap(-1.0f);
    EXPECT_FALSE(rateFlown());
}

TEST_F(BaseModeTest, FlapsDontMatterInDamped)
{
    addFlapRule();
    setFlap(1.0f);
    EXPECT_FALSE(rateFlown());
    EXPECT_FALSE(baseModeRateBlocked());
    EXPECT_TRUE(baseModeFlapsDeployed());
}

TEST_F(BaseModeTest, BeepsOnceWhenFlapsBlockRateArmed)
{
    addFlapRule();
    mockRateSwitch = true;
    setFlap(1.0f);

    // Disarmed: only the mode-change beep, no flap warning
    rateFlown();
    EXPECT_NE(lastBeeps, 3);

    setFlap(-1.0f);
    rateFlown();
    ENABLE_ARMING_FLAG(ARMED);
    beepRequests = 0;

    // Leaving RATE requests the one mode-change beep (runtime_config.c), and the flap warning
    // after it, so the three beeps are what is heard
    setFlap(1.0f);
    rateFlown();
    EXPECT_EQ(lastBeeps, 3);
    const int requests = beepRequests;

    // Once: staying blocked requests nothing more
    rateFlown();
    rateFlown();
    EXPECT_EQ(beepRequests, requests);
}

// The interlock reads this frame's channel command within the input's limits
TEST_F(BaseModeTest, FlapPositionFromChannelCommand)
{
    addFlapRule();
    setFlap(0.4f);
    EXPECT_FLOAT_EQ(baseModeFlapPosition(), 40.0f);

    mixerInputsMutable(MIXER_IN_RC_CHANNEL_AUX1)->max = 200;
    EXPECT_FLOAT_EQ(baseModeFlapPosition(), 20.0f);
}
