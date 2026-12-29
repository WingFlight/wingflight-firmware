/*
 * This file is part of Wingflight.
 *
 * Wingflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Wingflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

/*
 * ESC telemetry from the serial port to escSensorData_t: the data age when the
 * frames stop.
 */

#include <stdint.h>
#include <string.h>

#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "build/debug.h"

#include "config/feature.h"

#include "drivers/motor.h"
#include "drivers/serial.h"

#include "flight/mixer.h"

#include "io/serial.h"

#include "pg/esc_sensor.h"
#include "pg/motor.h"

#include "scheduler/scheduler.h"

#include "sensors/esc_sensor.h"

// the storage PG_REGISTER would define
escSensorConfig_t escSensorConfig_System;
escSensorConfig_t escSensorConfig_Copy;
motorConfig_t motorConfig_System;

int32_t debug[DEBUG_VALUE_COUNT];
uint8_t debugMode;
uint8_t debugAxis;

const uint32_t baudRates[] = { 0 };
uint8_t armingFlags;
}

typedef std::vector<uint8_t> frame_t;

// after the boot delay of all protocols
static timeUs_t testTimeUs = 10000000;

static serialPort_t testPort;
static serialPortConfig_t testPortConfig;
static serialReceiveCallbackPtr testCallback;
static frame_t testReply;       // sent by the ESC after the next request

extern "C" {
timeUs_t micros(void) { return testTimeUs; }
timeMs_t millis(void) { return testTimeUs / 1000; }

bool featureIsEnabled(const uint32_t mask) { return mask == FEATURE_ESC_SENSOR; }
uint8_t getMotorCount(void) { return 1; }
bool motorIsEnabled(void) { return true; }
bool isMotorProtocolCastlePWM(void) { return false; }
void setTaskEnabled(taskId_e, bool) {}
void getTaskInfo(taskId_e, taskInfo_t *) {}
void rescheduleTask(taskId_e, timeDelta_t) {}
void blackboxLogCustomData(const uint8_t *, size_t) {}

const serialPortConfig_t *findSerialPortConfig(serialPortFunction_e) { return &testPortConfig; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr callback, void *, uint32_t, portMode_e, portOptions_e)
{
    testCallback = callback;
    return &testPort;
}
void closeSerialPort(serialPort_t *) {}
serialPortUsage_t *findSerialPortUsageByIdentifier(serialPortIdentifier_e) { return NULL; }
uint32_t serialRxBytesWaiting(const serialPort_t *) { return 0; }
uint8_t serialRead(serialPort_t *) { return 0; }
void serialWriteBuf(serialPort_t *, const uint8_t *data, int count)
{
    // half duplex: the request is received too
    for (int i = 0; i < count; i++) {
        testCallback(data[i], NULL);
    }
    for (uint8_t c : testReply) {
        testCallback(c, NULL);
    }
    testReply.clear();
}
}

// XDFLY, OMPHOBBY and ZTW share one implementation and differ in the sync byte
// of the parameter frames
typedef struct {
    uint8_t protocol;
    uint8_t sync;
    bool halfDuplex;
} xdflyVariant_t;

class XdflyTimeoutTest : public ::testing::TestWithParam<xdflyVariant_t> {
protected:
    virtual void SetUp()
    {
        escSensorConfigMutable()->protocol = GetParam().protocol;
        escSensorConfigMutable()->halfDuplex = GetParam().halfDuplex;
        ASSERT_TRUE(escSensorInit());

        if (GetParam().halfDuplex) {
            testReply = handshakeReply(GetParam().sync);
        }
        run(100);
        ASSERT_TRUE(testReply.empty()) << "no handshake request";
    }

    static void run(int ms)
    {
        for (int i = 0; i < ms; i += 4) {
            testTimeUs += 4000;
            escSensorProcess(testTimeUs);
        }
    }

    static frame_t handshakeReply(uint8_t sync)
    {
        frame_t frame = { sync, 8, 0xCD, 0x00, 0x55, 0x55 };
        uint16_t crc = 0xFFFF;
        for (uint8_t c : frame) {
            crc ^= c;
            for (int i = 0; i < 8; i++) {
                crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
            }
        }
        frame.push_back(crc >> 8);
        frame.push_back(crc & 0xFF);
        return frame;
    }

    static void telemetry(void)
    {
        frame_t frame(32, 0);
        frame[0] = 0xDD;        // sync
        frame[1] = 1;           // version
        frame[2] = 32;          // frame length
        frame[4] = 252;         // voltage
        for (uint8_t c : frame) {
            testCallback(c, NULL);
        }
    }
};

TEST_P(XdflyTimeoutTest, DataAgesWhenTheEscGoesSilent)
{
    const escSensorData_t *data = getEscSensorData(0);

    for (int i = 0; i < 40; i++) {
        telemetry();
        run(100);
        ASSERT_EQ(0, data->age);
        ASSERT_EQ(25200U, data->voltage);
    }

    // a short gap keeps the data valid
    run(2000);
    EXPECT_GT(data->age, 0);
    EXPECT_LE(data->age, ESC_BATTERY_AGE_MAX);

    run(4000);
    EXPECT_GT(data->age, ESC_BATTERY_AGE_MAX);

    // valid again with the next frame
    telemetry();
    run(100);
    EXPECT_EQ(0, data->age);
}

INSTANTIATE_TEST_SUITE_P(EscSensorTest, XdflyTimeoutTest, ::testing::Values(
    xdflyVariant_t { ESC_SENSOR_PROTO_XDFLY, 0xA5, false },
    xdflyVariant_t { ESC_SENSOR_PROTO_XDFLY, 0xA5, true },
    xdflyVariant_t { ESC_SENSOR_PROTO_OMPHOBBY, 0xA4, false },
    xdflyVariant_t { ESC_SENSOR_PROTO_OMPHOBBY, 0xA4, true },
    xdflyVariant_t { ESC_SENSOR_PROTO_ZTW, 0xA3, false },
    xdflyVariant_t { ESC_SENSOR_PROTO_ZTW, 0xA3, true }));
