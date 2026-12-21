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
#include "pg/pg.h"

bool mockRateSwitch = false;
bool IS_RC_MODE_ACTIVE(boxId_e boxId) { return boxId == BOXRATE && mockRateSwitch; }
void beeperConfirmationBeeps(uint8_t) {}
}

class BaseModeTest : public ::testing::Test {
  public:
    void SetUp() override
    {
        pgResetAll();
        mockRateSwitch = false;
        flightModeFlags = 0;
        armingFlags = 0;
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
