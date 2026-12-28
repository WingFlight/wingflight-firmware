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


#include <stdint.h>
#include <stdbool.h>

extern "C" {
#include "platform.h"

#include "pg/governor.h"
#include "pg/pg.h"

#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/governor.h"
#include "flight/motors.h"
#include "flight/pid.h"

#include "rx/rx.h"
}

#include "gtest/gtest.h"

static bool mainLinkUp;
static bool backupInControl;
static bool failsafe;
static bool switchOn;
static bool switchMissing;
static bool switchAssigned;
static float rpm;

extern "C" {
uint8_t armingFlags;
bool rxIsReceivingSignal(void) { return mainLinkUp; }
bool rxIsBackupInControl(void) { return backupInControl; }
bool failsafeIsActive(void) { return failsafe; }
bool IS_RC_MODE_ACTIVE(boxId_e) { return switchOn; }
bool isModeSwitchMissing(boxId_e) { return switchMissing; }
bool isModeActivationConditionPresent(boxId_e) { return switchAssigned; }
bool isMotorRpmSourceActive(uint8_t) { return true; }
float getMotorRPMf(uint8_t) { return rpm; }
float pidGetDT(void) { return 0.001f; }
}

// Idle hold at 20 % below 10 % stick, governor switch on, armed, main link up
class GovernorTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        governorConfigMutable()->governor_mode = GOVERNOR_MODE_THROTTLE;
        governorConfigMutable()->governor_throttle = 20;
        governorConfigMutable()->governor_handover = 10;
        governorConfigMutable()->governor_ceiling = 100;

        armingFlags = ARMED;
        failsafe = false;
        switchAssigned = true;
        switchMissing = false;
        rpm = 0;

        // Clear the governor's own state: a bypass, then the interlock
        setLink(false, false);
        switchOn = false;
        governorApply(0);
        setLink(true, false);
        governorApply(0);
        switchOn = true;
    }

    void setLink(bool main, bool backup)
    {
        mainLinkUp = main;
        backupInControl = backup;
    }

    float run(float throttle)
    {
        float out = 0;
        for (int i = 0; i < 2000; i++) {
            out = governorApply(throttle);
        }
        return out;
    }
};

TEST_F(GovernorTest, IdleHoldContinuesOnABackup)
{
    EXPECT_NEAR(0.2f, run(0), 1e-4f);

    setLink(false, true);
    // No step in the motor output at the takeover
    EXPECT_NEAR(0.2f, governorApply(0), 1e-4f);
    EXPECT_NEAR(0.2f, run(0), 1e-4f);

    setLink(true, false);
    EXPECT_NEAR(0.2f, governorApply(0), 1e-4f);
}

TEST_F(GovernorTest, SwitchOffHoldsTheMotorOffOnABackup)
{
    setLink(false, true);
    switchOn = false;
    EXPECT_FLOAT_EQ(0, run(0.6f));
}

TEST_F(GovernorTest, RpmRangeKeepsGoverningOnABackup)
{
    governorConfigMutable()->governor_mode = GOVERNOR_MODE_RPM_RANGE;
    governorConfigMutable()->governor_rpm_min = 2000;
    governorConfigMutable()->governor_rpm_max = 10000;
    governorConfigMutable()->governor_gain = 100;
    governorConfigMutable()->governor_i_gain = 0;

    // 6000 RPM wanted, 5500 measured: P alone asks for 25 %
    rpm = 5500;
    EXPECT_NEAR(0.25f, run(0.5f), 1e-3f);

    setLink(false, true);
    EXPECT_NEAR(0.25f, governorApply(0.5f), 1e-3f);
    EXPECT_NEAR(0.25f, run(0.5f), 1e-3f);
}

TEST_F(GovernorTest, BypassedWhenTheBackupLacksTheSwitch)
{
    run(0);
    setLink(false, true);
    switchMissing = true;

    // Stick center reads as on: must not force the idle
    EXPECT_FLOAT_EQ(0, governorApply(0));
    // Stick center reads as off: must not cut the motor
    switchOn = false;
    EXPECT_FLOAT_EQ(0.6f, governorApply(0.6f));
}

TEST_F(GovernorTest, MainReturningDoesntCutTheMotorBeforeTheSwitchIsRead)
{
    setLink(false, true);
    switchMissing = true;
    switchOn = false;
    EXPECT_FLOAT_EQ(0.6f, governorApply(0.6f));

    setLink(true, false);
    EXPECT_FLOAT_EQ(0.6f, governorApply(0.6f));

    switchMissing = false;
    switchOn = true;
    EXPECT_FLOAT_EQ(0.6f, governorApply(0.6f));
}

TEST_F(GovernorTest, EveryLinkDownCutsAtOnce)
{
    EXPECT_NEAR(0.2f, run(0), 1e-4f);
    setLink(false, false);
    EXPECT_FLOAT_EQ(0, governorApply(0));
}

TEST_F(GovernorTest, FailsafeCutsAtOnceOnABackup)
{
    setLink(false, true);
    EXPECT_NEAR(0.2f, run(0), 1e-4f);
    failsafe = true;
    EXPECT_FLOAT_EQ(0, governorApply(0));
}
