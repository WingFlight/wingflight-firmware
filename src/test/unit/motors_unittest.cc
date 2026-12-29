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


#include <stdint.h>
#include <stdbool.h>

extern "C" {
#include "platform.h"

#include "build/debug.h"

#include "config/feature.h"

#include "drivers/motor.h"

#include "fc/runtime_config.h"

#include "flight/motors.h"
#include "flight/pid.h"

#include "pg/esc_sensor.h"
#include "pg/motor.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "sensors/esc_sensor.h"
#include "sensors/gyro.h"

PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);
PG_REGISTER(escSensorConfig_t, escSensorConfig, PG_ESC_SENSOR_CONFIG, 0);
}

#include "gtest/gtest.h"

static bool escSensorFeature;
static bool escActive;
static bool escRpmAvailable;
static uint32_t escErpm;

extern "C" {
uint8_t armingFlags;
int32_t debug[DEBUG_VALUE_COUNT];
uint8_t debugMode;
gyro_t gyro;

bool featureIsEnabled(const uint32_t mask) { return escSensorFeature && mask == FEATURE_ESC_SENSOR; }
bool isEscSensorActive(void) { return escActive; }
bool isEscSensorRpmAvailable(uint8_t motor) { return motor == 0 && escRpmAvailable; }
uint32_t getEscSensorRPM(uint8_t motor) { return motor == 0 && escRpmAvailable ? escErpm : 0; }
bool isMotorProtocolSrxl2(void) { return false; }
bool isMotorProtocolDshot(void) { return false; }
void motorDevInit(const motorDevConfig_t *, uint8_t) {}
void motorWriteAll(float *) {}
float mixerGetOutput(uint8_t) { return 0; }
float pidGetDT(void) { return 0.001f; }
uint32_t micros(void) { return 0; }
void delay(uint32_t) {}
}

class MotorsRpmSourceTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        motorConfigMutable()->dev.ioTags[0] = 1;
        motorConfigMutable()->motorPoleCount[0] = 14;
        motorConfigMutable()->motorRpmLpf[0] = 50;
        gyro.targetRateHz = 1000;

        armingFlags = 0;
        escSensorFeature = true;
        escActive = false;
        escRpmAvailable = false;
        escErpm = 0;
        resetMotorOverride();
    }

    void boot(uint8_t protocol)
    {
        escSensorConfigMutable()->protocol = protocol;
        motorInit();
        rpmSourceInit();
    }

    void run(void)
    {
        for (int i = 0; i < 1000; i++) {
            motorUpdate(i * 1000);
        }
    }
};

TEST_F(MotorsRpmSourceTest, FbusEscReportingAfterBootIsUsed)
{
    boot(ESC_SENSOR_PROTO_FBUS);
    run();
    EXPECT_FALSE(isMotorRpmSourceActive(0));
    EXPECT_FALSE(isRpmSourceActive());
    EXPECT_EQ(0, getMotorRPM(0));

    escRpmAvailable = true;
    escErpm = 42000;
    run();
    EXPECT_TRUE(isMotorRpmSourceActive(0));
    EXPECT_TRUE(isRpmSourceActive());
    EXPECT_EQ(6000, getMotorRPM(0));
}

// The governor falls back to the stick when its RPM source is inactive
TEST_F(MotorsRpmSourceTest, FbusEscGoingSilentIsInactive)
{
    boot(ESC_SENSOR_PROTO_FBUS);
    escRpmAvailable = true;
    escErpm = 42000;
    run();
    ASSERT_TRUE(isMotorRpmSourceActive(0));

    escRpmAvailable = false;
    EXPECT_FALSE(isMotorRpmSourceActive(0));
    EXPECT_FALSE(isRpmSourceActive());

    escRpmAvailable = true;
    EXPECT_TRUE(isMotorRpmSourceActive(0));
}

TEST_F(MotorsRpmSourceTest, OtherEscProtocolsNeedAPortAtBoot)
{
    escRpmAvailable = true;

    boot(ESC_SENSOR_PROTO_HW5);
    EXPECT_FALSE(isMotorRpmSourceActive(0));

    escActive = true;
    boot(ESC_SENSOR_PROTO_HW5);
    EXPECT_TRUE(isMotorRpmSourceActive(0));
}

TEST_F(MotorsRpmSourceTest, NoSourceWithoutTheFeatureOrPoles)
{
    escRpmAvailable = true;

    escSensorFeature = false;
    boot(ESC_SENSOR_PROTO_FBUS);
    EXPECT_FALSE(isMotorRpmSourceActive(0));

    escSensorFeature = true;
    motorConfigMutable()->motorPoleCount[0] = 0;
    boot(ESC_SENSOR_PROTO_FBUS);
    EXPECT_FALSE(isMotorRpmSourceActive(0));
}
