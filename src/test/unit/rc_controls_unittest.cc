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
 * Disarming with the arm switch, on the main receiver and on a backup, through
 * the real rx.c, rc_modes.c and rc_controls.c. The receivers are fakes.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

extern "C" {
#include "platform.h"

#include "common/bitarray.h"

#include "pg/pg.h"
#include "pg/rx.h"
#include "pg/modes.h"

#include "fc/rc.h"
#include "fc/rc_modes.h"

#include "drivers/rx_input_backup.h"
#include "pg/rx_input_backup.h"
#include "fc/core.h"
#include "fc/rc_controls.h"
#include "flight/failsafe.h"
#include "io/beeper.h"
#include "scheduler/scheduler.h"
#include "sensors/gyro.h"

#include "rx/rx.h"

#include "build/debug.h"
#include "fc/runtime_config.h"
#include "io/serial.h"
}

#include "gtest/gtest.h"

// Fake receiver
static float rxChannels[MAX_SUPPORTED_RC_CHANNEL_COUNT];
static uint8_t rxStatus;

static float fakeReadRawRC(const rxRuntimeState_t *, uint8_t channel) { return rxChannels[channel]; }
static uint8_t fakeFrameStatus(rxRuntimeState_t *) { return rxStatus; }
static bool fakeProcessFrame(const rxRuntimeState_t *) { return true; }

static timeUs_t nowUs;
static int validDataCount;
static int failedDataCount;

static struct {
    bool active;
    uint8_t channelCount;
    float channel[MAX_SUPPORTED_RC_CHANNEL_COUNT];
} backup;
static bool failsafeActive;
static int disarmCount;

extern "C" {
timeUs_t micros(void) { return nowUs; }
timeMs_t millis(void) { return nowUs / 1000; }

uint16_t getFailsafeThrottle(void) { return 1000; }
bool isThrottleBidirectional(void) { return false; }
uint16_t getThrottleNeutral(void) { return 1500; }
uint16_t getFailsafeCenter(void) { return 1500; }

void failsafeOnValidDataReceived(void) { validDataCount++; }
void failsafeOnValidDataFailed(void) { failedDataCount++; }
void failsafeOnRxSuspend(uint32_t) {}
void failsafeOnRxResume(void) {}

bool taskUpdateRxMainInProgress(void) { return false; }

uint8_t debugMode;
int32_t debug[DEBUG_VALUE_COUNT];
float rcCommand[MAX_SUPPORTED_RC_CHANNEL_COUNT];

// Serial receivers are not under test
bool crsfRxInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool ibusInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool ibus2Init(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool jetiExBusInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool sbusInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool spektrumInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool sumdInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool sumhInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool xBusInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
void rxMspInit(const rxConfig_t *, rxRuntimeState_t *) {}
const serialPortConfig_t *findSerialPortConfig(serialPortFunction_e) { return NULL; }
serialPortUsage_t *findSerialPortUsageByIdentifier(serialPortIdentifier_e) { return NULL; }
void closeSerialPort(serialPort_t *) {}

void rxInputBackupPoll(void) {}
void rxInputBackupTrialTick(void) {}
bool rxInputBackupIsEnabled(void) { return true; }
// Both backups report the same values
bool rxInputBackupPortIsEnabled(uint8_t) { return true; }
bool rxInputBackupPortIsActive(uint8_t) { return backup.active; }
int8_t rxInputBackupGetActiveIndex(void) { return backup.active ? 0 : -1; }
uint8_t rxInputBackupPortGetChannelCount(uint8_t) { return backup.channelCount; }
// As the driver: a channel the frame doesn't carry reads as stick center
float rxInputBackupPortGetChannel(uint8_t, uint8_t channel) { return channel < backup.channelCount ? backup.channel[channel] : 1500; }

bool failsafeIsActive(void) { return failsafeActive; }
void disarm(flightLogDisarmReason_e reason)
{
    EXPECT_EQ(DISARM_REASON_SWITCH, reason);
    disarmCount++;
    DISABLE_ARMING_FLAG(ARMED);
}
void tryArm(void) {}
void resetTryingToArm(void) {}
bool isTryingToArm(void) { return false; }
timeDelta_t getTaskDeltaTimeUs(taskId_e) { return 5000; }
void beeper(beeperMode_e) {}
void beeperConfirmationBeeps(uint8_t) {}
void gyroStartCalibration(bool) {}
void changePidProfile(uint8_t) {}
void changeControlRateProfile(uint8_t) {}
void saveConfigAndNotify(void) {}
void pinioBoxTaskControl(void) {}
void resetArmingDisabled(void) {}
bool gpsIsEnabled(void) { return false; }
void GPS_reset_home_position(void) {}
void baroSetGroundLevel(void) {}
void accStartCalibration(void) {}
void compassStartCalibration(void) {}
void applyAccelerometerTrimsDelta(union rollAndPitchTrims_u *) {}
void dashboardDisablePageCycling(void) {}
void dashboardEnablePageCycling(void) {}
}

static const int ARM_CHANNEL = CONTROL_CHANNEL_COUNT + 12;    // channel 17

class RcControlsTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        nowUs = 10 * 1000 * 1000;
        failsafeActive = false;
        disarmCount = 0;
        backup.active = true;
        backup.channelCount = 18;
        for (int i = 0; i < MAX_SUPPORTED_RC_CHANNEL_COUNT; i++)
            rxChannels[i] = backup.channel[i] = 1500;

        modeActivationConditionsMutable(0)->modeId = BOXARM;
        modeActivationConditionsMutable(0)->auxChannelIndex = ARM_CHANNEL - CONTROL_CHANNEL_COUNT;
        modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1700);
        modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(2100);

        rxInit();
        rxRuntimeState.rxProvider = RX_PROVIDER_SERIAL;
        rxRuntimeState.rcReadRawFn = fakeReadRawRC;
        rxRuntimeState.rcFrameStatusFn = fakeFrameStatus;
        rxRuntimeState.rcProcessFrameFn = fakeProcessFrame;
        rcControlsInit();

        armSwitch(true);
        run(200);
        ENABLE_ARMING_FLAG(ARMED);
    }

    void TearDown() override { DISABLE_ARMING_FLAG(ARMED); }

    static void armSwitch(bool on) { rxChannels[ARM_CHANNEL] = backup.channel[ARM_CHANNEL] = on ? 2000 : 1000; }

    static void run(int ms, uint8_t status = RX_FRAME_COMPLETE)
    {
        for (int i = 0; i < ms; i += 5) {
            nowUs += 5 * 1000;
            rxStatus = status;
            rxFrameCheck(nowUs, 5 * 1000);
            calculateRxChannelsAndUpdateFailsafe(nowUs);
            updateActivatedModes();
            processRcStickPositions();
        }
    }

    // Main RX lost, long enough for the backup to take over
    static void loseMain() { run(200, RX_FRAME_PENDING); }

    // Main RX voted out: its link stays up, but its sticks are wrong
    static void voteOutMain()
    {
        rxInputBackupConfigMutable()->mode = RX_INPUT_BACKUP_MODE_VOTE;
        run(200);
        rxChannels[ROLL] = 1900;
        run(500);
        ASSERT_EQ(0, rxGetBackupInControl());
        ASSERT_TRUE(rxIsReceivingSignal());
    }
};

TEST_F(RcControlsTest, DisarmsOnMain)
{
    run(500);
    EXPECT_EQ(0, disarmCount);
    armSwitch(false);
    run(30);
    EXPECT_EQ(1, disarmCount);
}

TEST_F(RcControlsTest, TakeoverKeepsArmed)
{
    loseMain();
    run(2000, RX_FRAME_PENDING);
    EXPECT_EQ(0, disarmCount);
}

TEST_F(RcControlsTest, DisarmsOnBackup)
{
    loseMain();
    armSwitch(false);
    run(90, RX_FRAME_PENDING);
    EXPECT_EQ(0, disarmCount);
    run(30, RX_FRAME_PENDING);
    EXPECT_EQ(1, disarmCount);
}

TEST_F(RcControlsTest, ShortGlitchesOnBackupDontDisarm)
{
    loseMain();
    for (int i = 0; i < 20; i++) {
        armSwitch(false);
        run(40, RX_FRAME_PENDING);
        armSwitch(true);
        run(10, RX_FRAME_PENDING);
    }
    EXPECT_EQ(0, disarmCount);
}

TEST_F(RcControlsTest, BackupWithoutTheArmChannelDoesntDisarm)
{
    backup.channelCount = 16;
    loseMain();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXARM));
    run(5000, RX_FRAME_PENDING);
    EXPECT_EQ(0, disarmCount);
}

TEST_F(RcControlsTest, ArmChannelBeyondTheMainChannelCountDoesntDisarm)
{
    // The main RX has 16 channels, so channel 17 of the backup never reaches rcInput.
    // Armed by channel 5; on the backup only channel 17 is on.
    DISABLE_ARMING_FLAG(ARMED);
    *modeActivationConditionsMutable(1) = *modeActivationConditions(0);
    modeActivationConditionsMutable(1)->auxChannelIndex = 0;
    rxInit();
    rxRuntimeState.rxProvider = RX_PROVIDER_SERIAL;
    rxRuntimeState.rcReadRawFn = fakeReadRawRC;
    rxRuntimeState.rcFrameStatusFn = fakeFrameStatus;
    rxRuntimeState.rcProcessFrameFn = fakeProcessFrame;
    activeRcChannelCount = 16;
    rcControlsInit();
    rxChannels[CONTROL_CHANNEL_COUNT] = 2000;
    backup.channel[CONTROL_CHANNEL_COUNT] = 1000;
    run(200);
    ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXARM));
    ENABLE_ARMING_FLAG(ARMED);

    loseMain();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXARM));
    run(1000, RX_FRAME_PENDING);
    EXPECT_EQ(0, disarmCount);
}

TEST_F(RcControlsTest, NoLinkOrFailsafeDoesntDisarm)
{
    // Every link down, switch last seen on, then stage 1 sets it off
    rxFailsafeChannelConfigsMutable(ARM_CHANNEL)->mode = RX_FAILSAFE_MODE_SET;
    rxFailsafeChannelConfigsMutable(ARM_CHANNEL)->step = CHANNEL_VALUE_TO_RXFAIL_STEP(1000);
    backup.active = false;
    run(2000, RX_FRAME_PENDING);
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXARM));
    EXPECT_EQ(0, disarmCount);

    backup.active = true;
    failsafeActive = true;
    armSwitch(false);
    run(1000, RX_FRAME_PENDING);
    EXPECT_EQ(0, disarmCount);
}

TEST_F(RcControlsTest, DisarmsWithMainVotedOut)
{
    voteOutMain();
    ASSERT_EQ(0, disarmCount);

    // The switch of the voted out receiver doesn't count
    rxChannels[ARM_CHANNEL] = 1000;
    run(1000);
    EXPECT_EQ(0, disarmCount);

    backup.channel[ARM_CHANNEL] = 1000;
    run(90);
    EXPECT_EQ(0, disarmCount);
    run(30);
    EXPECT_EQ(1, disarmCount);
}

TEST_F(RcControlsTest, MainVotedOutAndBackupWithoutTheArmChannelDoesntDisarm)
{
    backup.channelCount = 16;
    voteOutMain();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXARM));
    run(5000);
    EXPECT_EQ(0, disarmCount);
}
