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

#include "common/axis.h"
#include "common/time.h"

#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/airborne.h"
#include "flight/failsafe.h"
#include "flight/trim_capture.h"

#include "pg/rx.h"

#include "rx/rx.h"

rcControlsConfig_t rcControlsConfig_System;
uint8_t armingFlags;
uint16_t flightModeFlags;
float rcInput[MAX_SUPPORTED_RC_CHANNEL_COUNT];

static bool trimSwitch;
static bool manualSwitch;
static bool passthroughSwitch;
static bool airborne;
static bool receiving;
static bool failsafe;

bool IS_RC_MODE_ACTIVE(boxId_e boxId)
{
    switch (boxId) {
        case BOXTRIMCAPTURE: return trimSwitch;
        case BOXMANUAL: return manualSwitch;
        case BOXPASSTHROUGH: return passthroughSwitch;
        default: return false;
    }
}
bool isAirborne(void) { return airborne; }
bool rxIsReceivingSignal(void) { return receiving; }
bool failsafeIsActive(void) { return failsafe; }
float rcOffsetDeflection(int, float offsetUs) { return offsetUs / 500.0f; }
}

// The capture state is static in trim_capture.c and has no reset: every test starts from IDLE
// with the switch off for long enough to request again (see SetUp()).
class TrimCaptureTest : public ::testing::Test {
protected:
    timeUs_t now = 0;

    void SetUp() override
    {
        static timeUs_t clock = 0;
        clock += 100000000;     // well past anything the previous test left

        rcControlsConfigMutable()->rc_center = 1500;
        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
            rcInput[axis] = 1500;
        }
        armingFlags = ARMED;
        flightModeFlags = 0;    // DAMPED
        trimSwitch = manualSwitch = passthroughSwitch = false;
        airborne = receiving = true;
        failsafe = false;

        now = clock;
        run(5000);              // switch off: armed for a request, any old state expired
        ASSERT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    }

    // Runs the update every 10 ms (a 100 Hz RX) for this long
    void run(int ms)
    {
        for (int t = 0; t < ms; t += 10) {
            trimCaptureUpdate(now);
            now += 10000;
        }
    }
};

TEST_F(TrimCaptureTest, CapturesInDamped)
{
    rcInput[FD_ROLL] = 1450;
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
    run(1100);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURED, trimCaptureGetState());
    EXPECT_FLOAT_EQ(-50.0f, trimCaptureGetChannelOffsetUs(FD_ROLL));
    EXPECT_FLOAT_EQ(0.0f, trimCaptureGetChannelOffsetUs(FD_PITCH));
}

TEST_F(TrimCaptureTest, RefusedInRateAndShownFor3s)
{
    flightModeFlags = RATE_MODE;
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());

    // Holding the switch does not start a capture later, even once the mode allows it
    flightModeFlags = 0;
    run(2900);
    EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
    run(200);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    run(3000);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
}

TEST_F(TrimCaptureTest, RefusedWhenNotAllowed)
{
    // Each reason a request is dropped reports REFUSED, and the trim is left as it was
    const float before = trimCaptureGetChannelOffsetUs(FD_ROLL);

    struct { bool armed, flying, link, failsafe, passthrough; uint16_t modes; } cases[] = {
        { false, true,  true,  false, false, 0 },
        { true,  false, true,  false, false, 0 },
        { true,  true,  false, false, false, 0 },
        { true,  true,  true,  true,  false, 0 },
        { true,  true,  true,  false, true,  0 },
        { true,  true,  true,  false, false, ANGLE_MODE },
        { true,  true,  true,  false, false, ATTHOLD_MODE },
    };
    for (const auto &c : cases) {
        armingFlags = c.armed ? ARMED : 0;
        airborne = c.flying;
        receiving = c.link;
        failsafe = c.failsafe;
        passthroughSwitch = c.passthrough;
        flightModeFlags = c.modes;

        trimSwitch = true;
        rcInput[FD_ROLL] = 1400;
        run(1050);
        EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
        run(2000);
        EXPECT_FLOAT_EQ(before, trimCaptureGetChannelOffsetUs(FD_ROLL));

        trimSwitch = false;
        run(5000);
        EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    }
}

TEST_F(TrimCaptureTest, ManualOverridesALevelingMode)
{
    // MANUAL flies with stabilization off whatever else is on, so a capture is allowed
    manualSwitch = true;
    flightModeFlags = ANGLE_MODE;
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
}

TEST_F(TrimCaptureTest, SwitchOffDuringCaptureCancels)
{
    trimSwitch = true;
    run(1500);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
    trimSwitch = false;
    run(10);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
}

TEST_F(TrimCaptureTest, OnePressOneCapture)
{
    // After a request the switch has to be off for 0.2 s before it can ask again
    trimSwitch = true;
    run(2200);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURED, trimCaptureGetState());
    trimSwitch = false;
    run(100);           // off for less than 0.2 s
    trimSwitch = true;
    for (int t = 0; t < 5000; t += 10) {
        run(10);
        EXPECT_NE(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
        EXPECT_NE(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
    }
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
}
