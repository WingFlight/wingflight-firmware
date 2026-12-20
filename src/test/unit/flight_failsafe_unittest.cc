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

/*
 * Failsafe is driven by the RX link tracking in failsafe.c: rx.c reports
 * valid/failed frames, the scheduler checks the failure period, and the
 * result gates arming. Wingflight runs the stage 2 state machine in
 * failsafeUpdateState() (core.c starts monitoring at the first arm), so the
 * procedures are tested too: just-disarm on the ground, DROP, the AUTO-LAND
 * glide and the KILL switch. GPS rescue is not built into this test.
 */

#include <stdint.h>
#include <stdbool.h>

extern "C" {
#include "platform.h"

#include "pg/pg.h"
#include "pg/failsafe.h"

#include "fc/core.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"

#include "io/beeper.h"

uint32_t failsafeFailurePeriodMs(void);
}

#include "gtest/gtest.h"

static timeMs_t nowMs;
static bool receivingSignal;
static int disarmCount;
static bool throttleOff;
static bool failsafeSwitch;

extern "C" {
timeMs_t millis(void) { return nowMs; }
bool rxIsReceivingSignal(void) { return receivingSignal; }

bool IS_RC_MODE_ACTIVE(boxId_e box) { return box == BOXFAILSAFE && failsafeSwitch; }
bool isThrottleOff(void) { return throttleOff; }
bool isHandsOn(void) { return false; }
void disarm(flightLogDisarmReason_e) { disarmCount++; }
void beeper(beeperMode_e) {}
void beeperConfirmationBeeps(uint8_t) {}
}

class FailsafeTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        nowMs = 10000;
        receivingSignal = false;
        disarmCount = 0;
        throttleOff = true;
        failsafeSwitch = false;
        armingFlags = 0;
        flightModeFlags = 0;
        unsetArmingDisabled((armingDisableFlags_e)0xFFFFFFFF);

        failsafeInit();
        failsafeReset();
    }

    // rx.c reports valid frames every 10 ms while the link is good
    void receive(uint32_t ms)
    {
        for (uint32_t t = 0; t < ms; t += 10) {
            nowMs += 10;
            failsafeOnValidDataReceived();
            failsafeCheckDataFailurePeriod();
        }
    }

    // ...and failed frames while it is not
    void lose(uint32_t ms)
    {
        for (uint32_t t = 0; t < ms; t += 10) {
            nowMs += 10;
            failsafeOnValidDataFailed();
            failsafeCheckDataFailurePeriod();
        }
    }

    // No frame-level reports at all, only the scheduler check
    void silence(uint32_t ms)
    {
        for (uint32_t t = 0; t < ms; t += 10) {
            nowMs += 10;
            failsafeCheckDataFailurePeriod();
        }
    }

    // Stage 2: the scheduler runs failsafeUpdateState() every 10 ms alongside
    // the link reports
    void fly(uint32_t ms, bool link)
    {
        for (uint32_t t = 0; t < ms; t += 10) {
            nowMs += 10;
            if (link) {
                failsafeOnValidDataReceived();
            } else {
                failsafeOnValidDataFailed();
            }
            failsafeCheckDataFailurePeriod();
            failsafeUpdateState();
        }
    }

    // Link up, monitoring on, armed and flying with throttle
    void armInFlight(void)
    {
        receive(2000);
        ASSERT_TRUE(failsafeIsReceivingRxData());
        failsafeStartMonitoring();
        ENABLE_ARMING_FLAG(ARMED);
        throttleOff = false;
        fly(100, true);
    }

    static bool armingBlockedBy(armingDisableFlags_e flag)
    {
        return getArmingDisableFlags() & flag;
    }

    // Defaults: failsafe_delay 1.5 s, failsafe_recovery_delay 1.0 s
    static constexpr uint32_t FAILURE_MS = 1500;
    static constexpr uint32_t RECOVERY_MS = 1000;
};

TEST_F(FailsafeTest, InitialState)
{
    EXPECT_FALSE(failsafeIsReceivingRxData());
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_FALSE(failsafeIsMonitoring());
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(FAILURE_MS, failsafeFailurePeriodMs());
}

TEST_F(FailsafeTest, PeriodsHaveA200msMinimum)
{
    failsafeConfigMutable()->failsafe_delay = 0;
    failsafeConfigMutable()->failsafe_recovery_delay = 0;
    failsafeReset();
    EXPECT_EQ(200u, failsafeFailurePeriodMs());

    // Link comes up after just over 200 ms of valid data
    receive(200);
    EXPECT_FALSE(failsafeIsReceivingRxData());
    receive(20);
    EXPECT_TRUE(failsafeIsReceivingRxData());
}

TEST_F(FailsafeTest, LinkUpAfterRecoveryPeriod)
{
    receive(10);
    EXPECT_FALSE(failsafeIsReceivingRxData());
    // Arming stays blocked until the link has been good for the recovery period
    EXPECT_TRUE(armingBlockedBy(ARMING_DISABLED_BST));
    EXPECT_FALSE(armingBlockedBy(ARMING_DISABLED_RX_FAILSAFE));

    receive(RECOVERY_MS - 10);
    EXPECT_FALSE(failsafeIsReceivingRxData());

    // Strictly longer than the recovery period
    receive(20);
    EXPECT_TRUE(failsafeIsReceivingRxData());
    EXPECT_FALSE(armingBlockedBy(ARMING_DISABLED_BST));
}

TEST_F(FailsafeTest, ShortDropoutKeepsLink)
{
    receive(2000);
    ASSERT_TRUE(failsafeIsReceivingRxData());

    // Failed frames block arming at once, but the link holds for the failsafe delay
    lose(FAILURE_MS - 10);
    EXPECT_TRUE(failsafeIsReceivingRxData());
    EXPECT_TRUE(armingBlockedBy(ARMING_DISABLED_RX_FAILSAFE));

    // A good frame clears the arming block and the link was never lost
    receive(10);
    EXPECT_TRUE(failsafeIsReceivingRxData());
    EXPECT_FALSE(armingBlockedBy(ARMING_DISABLED_RX_FAILSAFE));
}

TEST_F(FailsafeTest, LinkDownAfterFailurePeriod)
{
    receive(2000);
    ASSERT_TRUE(failsafeIsReceivingRxData());

    lose(FAILURE_MS + 10);
    EXPECT_FALSE(failsafeIsReceivingRxData());
    EXPECT_TRUE(armingBlockedBy(ARMING_DISABLED_RX_FAILSAFE));
}

TEST_F(FailsafeTest, RecoveryNeedsFullPeriodOfGoodData)
{
    receive(2000);
    lose(FAILURE_MS + 10);
    ASSERT_FALSE(failsafeIsReceivingRxData());

    // Good data, but not yet for long enough
    receive(RECOVERY_MS / 2);
    EXPECT_FALSE(failsafeIsReceivingRxData());

    // Another dropout restarts the recovery period
    lose(50);
    receive(RECOVERY_MS - 10);
    EXPECT_FALSE(failsafeIsReceivingRxData());
    receive(20);
    EXPECT_TRUE(failsafeIsReceivingRxData());
}

TEST_F(FailsafeTest, SchedulerCheckDetectsSilence)
{
    // No reports at all (e.g. the receiver stopped sending): the scheduler check drops the link
    receive(2000);
    ASSERT_TRUE(failsafeIsReceivingRxData());

    silence(FAILURE_MS);
    EXPECT_TRUE(failsafeIsReceivingRxData());

    silence(10);
    EXPECT_FALSE(failsafeIsReceivingRxData());
    EXPECT_TRUE(armingBlockedBy(ARMING_DISABLED_RX_FAILSAFE));
}

TEST_F(FailsafeTest, RxSuspendExtendsFailurePeriod)
{
    receive(2000);

    // An EEPROM write suspends RX for 1.5 s; that time does not count as loss
    failsafeOnRxSuspend(1500 * 1000);
    silence(FAILURE_MS + 1000);
    EXPECT_TRUE(failsafeIsReceivingRxData());

    silence(600);
    EXPECT_FALSE(failsafeIsReceivingRxData());
}

TEST_F(FailsafeTest, RxResumeWithSignalRestoresLink)
{
    receive(2000);
    lose(FAILURE_MS + 10);
    ASSERT_FALSE(failsafeIsReceivingRxData());

    receivingSignal = true;
    failsafeOnRxResume();
    EXPECT_TRUE(failsafeIsReceivingRxData());

    // ...and restarts the failure timer
    silence(FAILURE_MS);
    EXPECT_TRUE(failsafeIsReceivingRxData());
}

TEST_F(FailsafeTest, RxResumeWithoutSignalKeepsLinkDown)
{
    // A config write after disarm must not report a dead link as recovered
    receive(2000);
    lose(FAILURE_MS + 10);
    ASSERT_FALSE(failsafeIsReceivingRxData());

    receivingSignal = false;
    failsafeOnRxResume();
    EXPECT_FALSE(failsafeIsReceivingRxData());
}

TEST_F(FailsafeTest, StateMachineIdleWithoutMonitoring)
{
    // core.c starts monitoring at the first arm; until then nothing happens
    EXPECT_FALSE(failsafeIsMonitoring());
    receive(2000);
    ENABLE_ARMING_FLAG(ARMED);
    throttleOff = false;
    fly(FAILURE_MS + 2000, false);

    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(0, disarmCount);
}

TEST_F(FailsafeTest, DropDisarmsAfterTheFailurePeriod)
{
    // Default procedure: DROP
    armInFlight();

    fly(FAILURE_MS - 100, false);
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_EQ(0, disarmCount);

    fly(200, false);
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_TRUE(FLIGHT_MODE(FAILSAFE_MODE));
    EXPECT_EQ(1, disarmCount);
    EXPECT_TRUE(armingBlockedBy(ARMING_DISABLED_FAILSAFE));
}

TEST_F(FailsafeTest, AutoLandGlidesForTheOffDelayThenDisarms)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    failsafeConfigMutable()->failsafe_off_delay = 30; // 3 s
    failsafeReset();
    armInFlight();

    fly(FAILURE_MS + 100, false);
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
    EXPECT_TRUE(FLIGHT_MODE(FAILSAFE_MODE));
    EXPECT_EQ(0, disarmCount);

    fly(2500, false);
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());
    EXPECT_EQ(0, disarmCount);

    fly(600, false);
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, disarmCount);
    // The glide after the motor cut stays in FAILSAFE_MODE (self-levelled) until the link returns
    EXPECT_TRUE(FLIGHT_MODE(FAILSAFE_MODE));
}

TEST_F(FailsafeTest, LinkBackDuringTheGlideHandsControlBack)
{
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    failsafeConfigMutable()->failsafe_off_delay = 100; // 10 s
    failsafeReset();
    armInFlight();

    fly(FAILURE_MS + 500, false);
    ASSERT_EQ(FAILSAFE_LANDING, failsafePhase());

    // The link counts as up again after the recovery period
    fly(RECOVERY_MS + 100, true);
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_FALSE(FLIGHT_MODE(FAILSAFE_MODE));
    EXPECT_EQ(0, disarmCount);
    EXPECT_TRUE(ARMING_FLAG(ARMED));
}

TEST_F(FailsafeTest, RearmOnlyAfterTheLinkIsBackForTheRecoveryPeriod)
{
    armInFlight();
    fly(FAILURE_MS + 100, false);
    ASSERT_EQ(1, disarmCount);
    DISABLE_ARMING_FLAG(ARMED); // disarm() is a stub here

    // Link up again: first the RX link recovery, then the failsafe's own period
    fly(RECOVERY_MS + 100, true);
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(armingBlockedBy(ARMING_DISABLED_FAILSAFE));

    fly(RECOVERY_MS + 100, true);
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_FALSE(armingBlockedBy(ARMING_DISABLED_FAILSAFE));
    EXPECT_FALSE(FLIGHT_MODE(FAILSAFE_MODE));
}

TEST_F(FailsafeTest, ThrottleLowOnTheGroundJustDisarms)
{
    // Armed on the ground with the throttle off for failsafe_throttle_low_delay (10 s):
    // a link loss disarms at once, whatever the procedure
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    failsafeReset();
    receive(2000);
    failsafeStartMonitoring();
    ENABLE_ARMING_FLAG(ARMED);
    throttleOff = true;
    fly(100, true);
    throttleOff = false;
    fly(100, true);   // throttle up briefly: starts the low-throttle timer again
    throttleOff = true;
    fly(10100, true); // then low for longer than the delay

    fly(FAILURE_MS + 100, false);
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_EQ(1, disarmCount);
}

TEST_F(FailsafeTest, FailsafeClearsTraditionalAndRestoresItOnRecovery)
{
    ENABLE_FLIGHT_MODE(TRADITIONAL_MODE);
    armInFlight();
    EXPECT_TRUE(FLIGHT_MODE(TRADITIONAL_MODE));

    fly(FAILURE_MS + 100, false);
    EXPECT_TRUE(FLIGHT_MODE(FAILSAFE_MODE));
    EXPECT_FALSE(FLIGHT_MODE(TRADITIONAL_MODE));
    EXPECT_FALSE(FLIGHT_MODE(RATE_MODE));

    DISABLE_ARMING_FLAG(ARMED); // disarm() is a stub here
    fly(RECOVERY_MS + 100, true);
    fly(RECOVERY_MS + 100, true);
    EXPECT_EQ(FAILSAFE_IDLE, failsafePhase());
    EXPECT_FALSE(FLIGHT_MODE(FAILSAFE_MODE));
    EXPECT_TRUE(FLIGHT_MODE(TRADITIONAL_MODE));
}

TEST_F(FailsafeTest, KillSwitchDisarmsAtOnce)
{
    failsafeConfigMutable()->failsafe_switch_mode = FAILSAFE_SWITCH_MODE_KILL;
    failsafeReset();
    armInFlight();

    failsafeSwitch = true;
    fly(10, true);
    EXPECT_EQ(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    EXPECT_TRUE(FLIGHT_MODE(FAILSAFE_MODE));
    EXPECT_EQ(1, disarmCount);
}
