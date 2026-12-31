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

#include <stdint.h>

extern "C" {
#include "platform.h"
#undef USE_DSHOT_TELEMETRY
#define USE_DSHOT_TELEMETRY
#include "drivers/dshot.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

TEST(DshotTelemetryTest, KnownPeriods)
{
    EXPECT_EQ(0, dshotTelemetryPeriodToErpm(0xfff));            // stopped
    EXPECT_EQ(600, dshotTelemetryPeriodToErpm(0x3f4));          // 500 << 1 us: 60000 eRPM
    EXPECT_EQ(6000, dshotTelemetryPeriodToErpm(100));           // 100 us: 600000 eRPM
    EXPECT_EQ(DSHOT_TELEMETRY_PERIOD_INVALID, dshotTelemetryPeriodToErpm(0));
    EXPECT_EQ(DSHOT_TELEMETRY_PERIOD_INVALID, dshotTelemetryPeriodToErpm(0xe00));
}

TEST(DshotTelemetryTest, ShorterPeriodIsFaster)
{
    for (int exponent = 0; exponent < 8; exponent++) {
        uint32_t last = 0x10000;
        for (int mantissa = 1; mantissa < 0x200; mantissa++) {
            const uint16_t value = (exponent << 9) | mantissa;
            if (value == 0xfff) {
                continue;
            }
            const uint32_t erpm = dshotTelemetryPeriodToErpm(value);
            ASSERT_LE(erpm, last) << value;
            if (erpm != DSHOT_TELEMETRY_PERIOD_INVALID) {
                ASSERT_NEAR(600000.0 / (mantissa << exponent), erpm, 0.501) << value;
            }
            last = erpm;
        }
    }
}
