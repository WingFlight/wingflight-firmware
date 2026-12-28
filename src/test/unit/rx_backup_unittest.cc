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
 * rx.c with backup receivers: which receiver ends up in rcInput, in PRIORITY
 * and VOTE mode. The main receiver and the backup ports are fakes, the vote
 * itself is the real one (see rx_vote_unittest.cc).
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

#include "rx/rx.h"
#include "rx/rx_vote.h"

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

// Fake backup ports
static struct {
    bool enabled, active;
    float channel[MAX_SUPPORTED_RC_CHANNEL_COUNT];
} backup[RX_INPUT_BACKUP_COUNT];

static timeUs_t nowUs;
static int validDataCount;
static int failedDataCount;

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

uint8_t armingFlags;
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
bool rxInputBackupIsEnabled(void) { return backup[0].enabled || backup[1].enabled; }
bool rxInputBackupPortIsEnabled(uint8_t index) { return backup[index].enabled; }
bool rxInputBackupPortIsActive(uint8_t index) { return backup[index].active; }
uint8_t rxInputBackupPortGetChannelCount(uint8_t) { return MAX_SUPPORTED_RC_CHANNEL_COUNT; }
float rxInputBackupPortGetChannel(uint8_t index, uint8_t channel) { return backup[index].channel[channel]; }
int8_t rxInputBackupGetActiveIndex(void) { return backup[0].active ? 0 : backup[1].active ? 1 : -1; }
}

class RxBackupTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        // Receivers send throttle on channel 2, yaw on 3
        parseRcChannels("AETR1234", rxConfigMutable());
        nowUs = 1000 * 1000;
        validDataCount = failedDataCount = 0;
        boxBitmask_t none;
        memset(&none, 0, sizeof(none));
        rcModeUpdate(&none);
        for (int i = 0; i < RX_INPUT_BACKUP_COUNT; i++)
            backup[i].enabled = backup[i].active = true;
        sticks(1500);

        rxInit();
        rxRuntimeState.rxProvider = RX_PROVIDER_SERIAL;
        rxRuntimeState.rcReadRawFn = fakeReadRawRC;
        rxRuntimeState.rcFrameStatusFn = fakeFrameStatus;
        rxRuntimeState.rcProcessFrameFn = fakeProcessFrame;
    }

    static void fill(float *channels, float value)
    {
        for (int i = 0; i < MAX_SUPPORTED_RC_CHANNEL_COUNT; i++)
            channels[i] = value;
    }

    // Same value on every receiver
    static void sticks(float value)
    {
        fill(rxChannels, value);
        fill(backup[0].channel, value);
        fill(backup[1].channel, value);
    }

    static void run(int ms, uint8_t status = RX_FRAME_COMPLETE)
    {
        for (int i = 0; i < ms; i += 5) {
            nowUs += 5 * 1000;
            rxStatus = status;
            rxFrameCheck(nowUs, 5 * 1000);
            calculateRxChannelsAndUpdateFailsafe(nowUs);
        }
    }

    static void setVoting() { rxInputBackupConfigMutable()->mode = RX_INPUT_BACKUP_MODE_VOTE; }
};

TEST_F(RxBackupTest, DefaultModeIsPriority)
{
    EXPECT_EQ(RX_INPUT_BACKUP_MODE_PRIORITY, rxInputBackupConfig()->mode);
    EXPECT_FALSE(rxIsVoting());
}

TEST_F(RxBackupTest, PriorityIgnoresDisagreement)
{
    run(500);
    fill(rxChannels, 1900);
    run(1000);
    EXPECT_EQ(-1, rxGetBackupInControl());
    EXPECT_EQ(1900, rcInput[ROLL]);
}

TEST_F(RxBackupTest, PriorityChain)
{
    run(500);
    fill(backup[0].channel, 1600);
    fill(backup[1].channel, 1700);
    run(200, RX_FRAME_PENDING);
    EXPECT_EQ(0, rxGetBackupInControl());
    EXPECT_EQ(1600, rcInput[ROLL]);
    EXPECT_TRUE(rxAreFlightChannelsValid());

    backup[0].active = false;
    run(5, RX_FRAME_PENDING);
    EXPECT_EQ(1, rxGetBackupInControl());
    EXPECT_EQ(1700, rcInput[ROLL]);
    EXPECT_EQ(1700, rcChannel[ROLL]);

    run(5);
    EXPECT_EQ(-1, rxGetBackupInControl());
    EXPECT_EQ(1500, rcInput[ROLL]);
}

TEST_F(RxBackupTest, FailsafeFrameValuesAreNeverFlown)
{
    for (const uint8_t flag : { RX_FRAME_FAILSAFE, RX_FRAME_DROPPED }) {
        fill(rxChannels, 1500);
        run(500);
        // The main receiver goes straight to its failsafe positions
        fill(rxChannels, 1000);
        for (int ms = 0; ms < 300; ms += 5) {
            run(5, RX_FRAME_COMPLETE | flag);
            ASSERT_EQ(1500, rcInput[ROLL]) << ms << " ms";
        }
        EXPECT_EQ(0, rxGetBackupInControl());
    }
}

TEST_F(RxBackupTest, FailsafeFrameThenSilence)
{
    run(500);
    fill(rxChannels, 1000);
    run(5, RX_FRAME_COMPLETE | RX_FRAME_FAILSAFE);
    for (int ms = 0; ms < 300; ms += 5) {
        run(5, RX_FRAME_PENDING);
        ASSERT_EQ(1500, rcInput[ROLL]) << ms << " ms";
    }

    // A good frame is used at once
    fill(rxChannels, 1200);
    run(5);
    EXPECT_EQ(1200, rcInput[ROLL]);
}

TEST_F(RxBackupTest, VoteNeedsBothBackups)
{
    setVoting();
    EXPECT_TRUE(rxIsVoting());
    backup[1].enabled = backup[1].active = false;
    EXPECT_FALSE(rxIsVoting());

    run(500);
    fill(rxChannels, 1900);
    run(1000);
    EXPECT_EQ(-1, rxGetBackupInControl());

    // and still fails over
    run(200, RX_FRAME_PENDING);
    EXPECT_EQ(0, rxGetBackupInControl());
}

TEST_F(RxBackupTest, VotedOutMainHandsOverEveryChannel)
{
    setVoting();
    run(500);
    ASSERT_EQ(-1, rxGetBackupInControl());

    fill(rxChannels, 1900);
    backup[0].channel[2] = backup[1].channel[2] = 1200;     // throttle
    backup[0].channel[3] = backup[1].channel[3] = 1550;     // yaw
    backup[0].channel[AUX1] = backup[1].channel[AUX1] = 1800;
    run(500);

    EXPECT_EQ(0, rxGetBackupInControl());
    EXPECT_TRUE(rxIsReceivingSignal());
    EXPECT_TRUE(rxAreFlightChannelsValid());
    EXPECT_EQ(1500, rcInput[ROLL]);
    EXPECT_EQ(1200, rcInput[THROTTLE]);
    EXPECT_EQ(1550, rcInput[YAW]);
    EXPECT_EQ(1800, rcInput[AUX1]);
    // Bus outputs passing on RX channels must not get the bad receiver
    EXPECT_EQ(1200, rcChannel[THROTTLE]);
    // It stays out, however long it goes on
    run(5000);
    EXPECT_EQ(0, rxGetBackupInControl());
}

TEST_F(RxBackupTest, VoteAllLinksDownIsFailsafe)
{
    setVoting();
    run(500);
    backup[0].active = backup[1].active = false;
    run(1000, RX_FRAME_PENDING);
    EXPECT_EQ(-1, rxGetBackupInControl());
    EXPECT_FALSE(rxAreFlightChannelsValid());
    EXPECT_EQ(1000, rcInput[THROTTLE]);
    EXPECT_GT(failedDataCount, 0);
}
