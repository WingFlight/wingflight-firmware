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
#include <stdbool.h>

extern "C" {
#include "platform.h"
#include "drivers/io.h"
#include "drivers/time.h"
#include "drivers/bus_i2c_utils.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define SCL ((IO_t)1)
#define SDA ((IO_t)2)

// The bus as open drain lines: low when the master or the slave pulls it low
static bool masterScl, masterSda;       // true = released
static int clocksUntilSdaRelease;       // the slave holds SDA low for this many clocks
static int sclStretchPolls;             // polls the slave stretches each data clock for, -1 = forever
static int stretchLeft;
static int clocks, stops;
static uint32_t elapsedUs;

static bool sda(void) { return masterSda && clocksUntilSdaRelease <= 0; }
static bool scl(void) { return masterScl && stretchLeft == 0; }

static void setup(int heldClocks, int stretch)
{
    masterScl = masterSda = true;
    clocksUntilSdaRelease = heldClocks;
    sclStretchPolls = stretch;
    stretchLeft = 0;
    clocks = stops = 0;
    elapsedUs = 0;
}

extern "C" {
void IOConfigGPIO(IO_t, ioConfig_t) {}

void IOHi(IO_t io)
{
    if (io == SCL) {
        if (!masterScl) {
            masterScl = true;
            clocks++;
            // The tenth clock is the STOP, which a working slave does not stretch
            stretchLeft = (clocks <= 9 || sclStretchPolls < 0) ? sclStretchPolls : 0;
            clocksUntilSdaRelease--;
        }
    } else {
        const bool before = sda();
        masterSda = true;
        if (!before && sda() && scl()) {
            stops++;
        }
    }
}

void IOLo(IO_t io)
{
    if (io == SCL) {
        masterScl = false;
        stretchLeft = 0;
    } else {
        // SDA may only fall while SCL is low, or it is a START
        EXPECT_FALSE(scl());
        masterSda = false;
    }
}

bool IORead(IO_t io)
{
    if (io == SCL) {
        const bool value = scl();
        if (stretchLeft > 0) {
            stretchLeft--;
        }
        return value;
    }
    return sda();
}

void delayMicroseconds(timeUs_t us) { elapsedUs += us; }
}

TEST(I2cUnstickTest, IdleBusGetsAStop)
{
    setup(0, 0);
    EXPECT_TRUE(i2cUnstick(SCL, SDA));
    EXPECT_EQ(1, stops);
}

// A slave reset in the middle of a read holds SDA until its byte is clocked out
TEST(I2cUnstickTest, FreesASlaveInTheMiddleOfAByte)
{
    for (int held = 1; held <= 9; held++) {
        setup(held, 0);
        EXPECT_TRUE(i2cUnstick(SCL, SDA)) << held;
        EXPECT_EQ(1, stops) << held;
    }
}

TEST(I2cUnstickTest, ReportsShortedLines)
{
    setup(1000, 0);
    EXPECT_FALSE(i2cUnstick(SCL, SDA));

    setup(0, -1);
    EXPECT_FALSE(i2cUnstick(SCL, SDA));
}

// It runs in init(): a bus that never recovers may not hang the boot
TEST(I2cUnstickTest, GivesUpOnEndlessClockStretching)
{
    setup(1000, -1);
    EXPECT_FALSE(i2cUnstick(SCL, SDA));
    EXPECT_LT(elapsedUs, 10000u);
}

TEST(I2cUnstickTest, WaitsForShortClockStretching)
{
    setup(5, 3);
    EXPECT_TRUE(i2cUnstick(SCL, SDA));
}
