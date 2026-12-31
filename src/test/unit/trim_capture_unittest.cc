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
#include "flight/reverse_flight.h"
#include "flight/trim_capture.h"

#include "config/config.h"

#include "pg/rx.h"
#include "pg/trim_capture.h"

#include "rx/rx.h"
#include "sensors/gyro.h"

rcControlsConfig_t rcControlsConfig_System;
trimCaptureConfig_t trimCaptureConfig_System;
uint8_t armingFlags;
uint16_t flightModeFlags;
float rcInput[MAX_SUPPORTED_RC_CHANNEL_COUNT];
gyro_t gyro;

static bool trimSwitch;
static bool manualSwitch;
static bool passthroughSwitch;
static bool airborne;
static bool receiving;
static bool failsafe;
static bool reverseFlight;
static bool surfacesForward;
static uint32_t armingDisabled;
static int eepromWrites;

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
armingDisableFlags_e getArmingDisableFlags(void) { return (armingDisableFlags_e)armingDisabled; }
void writeEEPROMDelayed(int) { eepromWrites++; }
bool reverseFlightIsEnabled(void) { return reverseFlight; }
bool reverseFlightSurfacesForward(void) { return surfacesForward; }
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
            gyro.gyroADCf[axis] = 0.0f;
        }
        armingFlags = ARMED;
        flightModeFlags = 0;    // DAMPED
        trimSwitch = manualSwitch = passthroughSwitch = false;
        airborne = receiving = true;
        failsafe = false;
        reverseFlight = surfacesForward = false;
        armingDisabled = 0;
        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
            trimCaptureConfigMutable()->offset[axis] = 0;
        }

        now = clock;
        run(5000);              // switch off: armed for a request, any old state expired
        ASSERT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
        eepromWrites = 0;
    }

    // A ground save: disarmed on the bench, the switch held until the capture finishes
    void groundSave(float roll, float pitch)
    {
        armingFlags = 0;
        airborne = false;
        rcInput[FD_ROLL] = roll;
        rcInput[FD_PITCH] = pitch;
        trimSwitch = true;
        run(2200);
        trimSwitch = false;
        run(300);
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
    EXPECT_EQ(TRIM_CAPTURE_REASON_NONE, trimCaptureGetReason());
}

TEST_F(TrimCaptureTest, RefusedInLevelingModeAndShownFor3s)
{
    flightModeFlags = ANGLE_MODE;
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
    EXPECT_EQ(TRIM_CAPTURE_REASON_MODE, trimCaptureGetReason());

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

    struct { bool armed, flying, failsafe, passthrough; uint16_t modes; uint32_t disabled; trimCaptureReason_e reason; } cases[] = {
        { true,  false, false, false, 0, 0, TRIM_CAPTURE_REASON_NOT_AIRBORNE },          // armed, still on the ground
        { true,  true,  true,  false, 0, 0, TRIM_CAPTURE_REASON_FAILSAFE },
        { true,  true,  false, true,  0, 0, TRIM_CAPTURE_REASON_MODE },
        { true,  true,  false, false, ANGLE_MODE, 0, TRIM_CAPTURE_REASON_MODE },
        { true,  true,  false, false, ATTHOLD_MODE, 0, TRIM_CAPTURE_REASON_MODE },
        { false, false, true,  false, 0, 0, TRIM_CAPTURE_REASON_FAILSAFE },              // ground save in failsafe
        { false, false, false, false, 0, ARMING_DISABLED_MSP, TRIM_CAPTURE_REASON_CONFIGURATOR },
        { false, false, false, false, 0, ARMING_DISABLED_CLI, TRIM_CAPTURE_REASON_CLI },
    };
    for (const auto &c : cases) {
        armingFlags = c.armed ? ARMED : 0;
        airborne = c.flying;
        failsafe = c.failsafe;
        armingDisabled = c.disabled;
        passthroughSwitch = c.passthrough;
        flightModeFlags = c.modes;

        trimSwitch = true;
        rcInput[FD_ROLL] = 1400;
        run(1050);
        EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
        EXPECT_EQ(c.reason, trimCaptureGetReason());
        run(2000);
        EXPECT_FLOAT_EQ(before, trimCaptureGetChannelOffsetUs(FD_ROLL));

        trimSwitch = false;
        run(5000);
        EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    }
    EXPECT_EQ(0, eepromWrites);
}

// Bidirectional (4D) throttle: only while flying forward
TEST_F(TrimCaptureTest, RefusedInReverseFlight)
{
    reverseFlight = true;
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
    EXPECT_EQ(TRIM_CAPTURE_REASON_REVERSE, trimCaptureGetReason());

    trimSwitch = false;
    run(5000);
    surfacesForward = true;
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());

    // Reversing during the capture ends it
    surfacesForward = false;
    run(100);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    EXPECT_EQ(TRIM_CAPTURE_REASON_REVERSE, trimCaptureGetReason());

    // The ground save is made disarmed, where the direction says nothing
    trimSwitch = false;
    run(1000);
    armingFlags = 0;
    airborne = false;
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
}

TEST_F(TrimCaptureTest, NoRequestWithoutLink)
{
    // Every switch reads off before the first frame: a switch left on at power-up is not an
    // off-then-on request when the link comes up
    armingFlags = 0;
    airborne = false;
    receiving = false;
    run(1000);
    trimSwitch = true;
    run(500);
    receiving = true;
    run(5000);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    EXPECT_EQ(0, eepromWrites);

    // A request made with the link down is not acted on either
    trimSwitch = false;
    run(1000);
    receiving = false;
    trimSwitch = true;
    run(1500);
    receiving = true;
    run(3000);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
}

TEST_F(TrimCaptureTest, GroundSaveWritesEeprom)
{
    armingFlags = 0;
    airborne = false;
    rcInput[FD_ROLL] = 1460;
    rcInput[FD_PITCH] = 1530;
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
    EXPECT_FALSE(trimCaptureSaved());
    run(1100);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURED, trimCaptureGetState());
    EXPECT_TRUE(trimCaptureSaved());
    EXPECT_EQ(1, eepromWrites);
    EXPECT_EQ(-40, trimCaptureConfig()->offset[FD_ROLL]);
    EXPECT_EQ(30, trimCaptureConfig()->offset[FD_PITCH]);
    EXPECT_EQ(0, trimCaptureConfig()->offset[FD_YAW]);
    EXPECT_FLOAT_EQ(-40.0f, trimCaptureGetChannelOffsetUs(FD_ROLL));
    EXPECT_FLOAT_EQ(30.0f, trimCaptureGetChannelOffsetUs(FD_PITCH));

    run(3000);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    EXPECT_FALSE(trimCaptureSaved());
    EXPECT_EQ(1, eepromWrites);
}

TEST_F(TrimCaptureTest, FlightCaptureIsNotSaved)
{
    rcInput[FD_ROLL] = 1450;
    trimSwitch = true;
    run(2200);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURED, trimCaptureGetState());
    EXPECT_FALSE(trimCaptureSaved());
    EXPECT_EQ(0, eepromWrites);
    EXPECT_EQ(0, trimCaptureConfig()->offset[FD_ROLL]);
}

TEST_F(TrimCaptureTest, SavedTrimAppliesUntilAFlightCapture)
{
    groundSave(1460, 1500);
    EXPECT_FLOAT_EQ(-40.0f, trimCaptureGetChannelOffsetUs(FD_ROLL));

    // An in-flight capture replaces it in RAM, without touching the saved trim
    armingFlags = ARMED;
    airborne = true;
    rcInput[FD_ROLL] = 1450;
    trimSwitch = true;
    run(2200);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURED, trimCaptureGetState());
    EXPECT_FLOAT_EQ(-50.0f, trimCaptureGetChannelOffsetUs(FD_ROLL));
    EXPECT_EQ(-40, trimCaptureConfig()->offset[FD_ROLL]);
    trimSwitch = false;
    run(300);

    // A later ground save is the trim again
    groundSave(1520, 1500);
    EXPECT_FLOAT_EQ(20.0f, trimCaptureGetChannelOffsetUs(FD_ROLL));
    EXPECT_EQ(20, trimCaptureConfig()->offset[FD_ROLL]);
    EXPECT_EQ(2, eepromWrites);
}

TEST_F(TrimCaptureTest, GroundSaveOverTheLimitIsRefusedAndShownFor3s)
{
    // A previous saved trim is kept when a later capture is refused
    groundSave(1460, 1500);
    EXPECT_TRUE(trimCaptureSaved());
    EXPECT_EQ(-40, trimCaptureConfig()->offset[FD_ROLL]);
    const uint32_t revision = trimCaptureGetRevision();
    run(3000);
    ASSERT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());

    groundSave(1500, 1700);     // 0.40 of full stick
    EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
    EXPECT_EQ(TRIM_CAPTURE_REASON_TOO_FAR, trimCaptureGetReason());
    EXPECT_FALSE(trimCaptureSaved());
    EXPECT_EQ(1, eepromWrites);
    EXPECT_EQ(-40, trimCaptureConfig()->offset[FD_ROLL]);
    EXPECT_EQ(0, trimCaptureConfig()->offset[FD_PITCH]);
    EXPECT_FLOAT_EQ(-40.0f, trimCaptureGetChannelOffsetUs(FD_ROLL));
    EXPECT_EQ(revision, trimCaptureGetRevision());

    run(3100);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
}

TEST_F(TrimCaptureTest, FlightCaptureOverTheLimitIsRefused)
{
    // An earlier in-flight capture stays in use when a later one is refused
    rcInput[FD_ROLL] = 1450;
    trimSwitch = true;
    run(2200);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURED, trimCaptureGetState());
    EXPECT_FLOAT_EQ(-50.0f, trimCaptureGetChannelOffsetUs(FD_ROLL));
    const uint32_t revision = trimCaptureGetRevision();

    trimSwitch = false;
    run(3000);
    ASSERT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());

    rcInput[FD_ROLL] = 1500;
    rcInput[FD_PITCH] = 1700;   // 0.40 of full stick
    trimSwitch = true;
    run(2200);
    EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
    EXPECT_EQ(TRIM_CAPTURE_REASON_TOO_FAR, trimCaptureGetReason());
    EXPECT_FLOAT_EQ(-50.0f, trimCaptureGetChannelOffsetUs(FD_ROLL));
    EXPECT_FLOAT_EQ(0.0f, trimCaptureGetChannelOffsetUs(FD_PITCH));
    EXPECT_EQ(revision, trimCaptureGetRevision());
    EXPECT_EQ(0, eepromWrites);
}

TEST_F(TrimCaptureTest, RotationEndsTheCapture)
{
    trimSwitch = true;
    run(1500);
    ASSERT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());

    // At the limit is still allowed
    gyro.gyroADCf[FD_ROLL] = 20.0f;
    run(50);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());

    gyro.gyroADCf[FD_ROLL] = 20.1f;
    run(10);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    EXPECT_EQ(TRIM_CAPTURE_REASON_MOVING, trimCaptureGetReason());
    EXPECT_EQ(0, eepromWrites);
    gyro.gyroADCf[FD_ROLL] = 0.0f;

    // Any axis counts
    for (int axis : { FD_PITCH, FD_YAW }) {
        trimSwitch = false;
        run(300);
        trimSwitch = true;
        run(1500);
        ASSERT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
        gyro.gyroADCf[axis] = -20.1f;
        run(10);
        EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
        EXPECT_EQ(TRIM_CAPTURE_REASON_MOVING, trimCaptureGetReason());
        gyro.gyroADCf[axis] = 0.0f;
    }
}

TEST_F(TrimCaptureTest, RevisionBumpsOnTrimChanges)
{
    const uint32_t start = trimCaptureGetRevision();

    // A refused request leaves the trim (and revision) alone
    flightModeFlags = ANGLE_MODE;
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
    EXPECT_EQ(start, trimCaptureGetRevision());
    flightModeFlags = 0;
    trimSwitch = false;
    run(5000);

    // In-flight capture
    trimSwitch = true;
    run(2200);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURED, trimCaptureGetState());
    EXPECT_EQ(start + 1, trimCaptureGetRevision());
    trimSwitch = false;
    run(5000);

    // Ground save
    groundSave(1460, 1500);
    EXPECT_EQ(start + 2, trimCaptureGetRevision());
    run(3000);

    // Clear bumps once; clearing nothing stored does not
    EXPECT_TRUE(trimCaptureClearSaved());
    EXPECT_EQ(start + 3, trimCaptureGetRevision());
    EXPECT_TRUE(trimCaptureClearSaved());
    EXPECT_EQ(start + 3, trimCaptureGetRevision());
}

TEST_F(TrimCaptureTest, MspSaveIgnoresTheSwitch)
{
    armingFlags = 0;
    airborne = false;
    armingDisabled = ARMING_DISABLED_MSP;   // the client asking is the one connected
    rcInput[FD_YAW] = 1480;
    EXPECT_TRUE(trimCaptureRequestSave(now));
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
    EXPECT_FALSE(trimCaptureRequestSave(now));  // one at a time
    run(1100);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURED, trimCaptureGetState());
    EXPECT_TRUE(trimCaptureSaved());
    EXPECT_EQ(-20, trimCaptureConfig()->offset[FD_YAW]);
    EXPECT_EQ(1, eepromWrites);
    EXPECT_FALSE(trimCaptureFlightActive());
}

TEST_F(TrimCaptureTest, MspSaveRefused)
{
    // Armed (even on the ground), no link, failsafe or the CLI open: REFUSED, nothing written
    struct { bool armed, link, failsafe; uint32_t disabled; trimCaptureReason_e reason; } cases[] = {
        { true,  true,  false, 0, TRIM_CAPTURE_REASON_ARMED },
        { false, false, false, 0, TRIM_CAPTURE_REASON_NO_LINK },
        { false, true,  true,  0, TRIM_CAPTURE_REASON_FAILSAFE },
        { false, true,  false, ARMING_DISABLED_CLI, TRIM_CAPTURE_REASON_CLI },
    };
    for (const auto &c : cases) {
        armingFlags = c.armed ? ARMED : 0;
        airborne = false;
        receiving = c.link;
        failsafe = c.failsafe;
        armingDisabled = c.disabled;
        EXPECT_FALSE(trimCaptureRequestSave(now));
        EXPECT_EQ(TRIM_CAPTURE_REFUSED, trimCaptureGetState());
        EXPECT_EQ(c.reason, trimCaptureGetReason());
        run(3100);
        EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    }
    EXPECT_EQ(0, eepromWrites);
}

TEST_F(TrimCaptureTest, MspSaveCancelledByArming)
{
    armingFlags = 0;
    airborne = false;
    EXPECT_TRUE(trimCaptureRequestSave(now));
    EXPECT_EQ(TRIM_CAPTURE_REASON_NONE, trimCaptureGetReason());
    run(500);
    armingFlags = ARMED;
    run(10);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    EXPECT_EQ(TRIM_CAPTURE_REASON_ARMED, trimCaptureGetReason());
    EXPECT_EQ(0, eepromWrites);
}

TEST_F(TrimCaptureTest, ClearSavedTrim)
{
    groundSave(1460, 1530);
    EXPECT_EQ(1, eepromWrites);

    // An in-flight capture in RAM goes too
    armingFlags = ARMED;
    airborne = true;
    rcInput[FD_ROLL] = 1450;
    trimSwitch = true;
    run(2200);
    trimSwitch = false;
    run(300);
    EXPECT_TRUE(trimCaptureFlightActive());

    EXPECT_FALSE(trimCaptureClearSaved());      // not while armed
    armingFlags = 0;
    EXPECT_TRUE(trimCaptureClearSaved());
    EXPECT_EQ(2, eepromWrites);
    EXPECT_FALSE(trimCaptureFlightActive());
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        EXPECT_EQ(0, trimCaptureConfig()->offset[axis]);
        EXPECT_FLOAT_EQ(0.0f, trimCaptureGetChannelOffsetUs(axis));
    }
}

TEST_F(TrimCaptureTest, ArmingDuringAGroundSaveCancelsIt)
{
    armingFlags = 0;
    airborne = false;
    trimSwitch = true;
    run(1500);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
    armingFlags = ARMED;
    run(10);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    run(2000);
    EXPECT_EQ(0, eepromWrites);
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
    EXPECT_EQ(TRIM_CAPTURE_REASON_SWITCH_RELEASED, trimCaptureGetReason());
}

TEST_F(TrimCaptureTest, SticksNotStillEndsAfter5s)
{
    trimSwitch = true;
    run(1050);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
    for (int t = 0; t < 5000 && trimCaptureGetState() == TRIM_CAPTURE_CAPTURING; t += 500) {
        rcInput[FD_PITCH] = (t / 500) % 2 ? 1480 : 1520;    // a stick moving every half second
        run(500);
    }
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    EXPECT_EQ(TRIM_CAPTURE_REASON_NOT_STILL, trimCaptureGetReason());
}

TEST_F(TrimCaptureTest, FlightCaptureEndedByDisarm)
{
    trimSwitch = true;
    run(1500);
    EXPECT_EQ(TRIM_CAPTURE_CAPTURING, trimCaptureGetState());
    armingFlags = 0;
    run(10);
    EXPECT_EQ(TRIM_CAPTURE_IDLE, trimCaptureGetState());
    EXPECT_EQ(TRIM_CAPTURE_REASON_DISARMED, trimCaptureGetReason());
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
