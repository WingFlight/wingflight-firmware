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

// flash.c on a board without a flash chip: CLI, MSP, the blackbox and mass
// storage all call in, and none of them may end up in a missing vTable

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

extern "C" {
#include "platform.h"
#include "drivers/bus_spi.h"
#include "drivers/flash.h"
#include "drivers/flash_m25p16.h"
#include "drivers/io.h"
#include "drivers/time.h"
#include "pg/flash.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
IO_t IOGetByTag(ioTag_t) { return IO_NONE; }
bool IOIsFreeOrPreinit(IO_t) { return true; }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}
void IOConfigGPIO(IO_t, ioConfig_t) {}
void IOHi(IO_t) {}
void delay(timeMs_t) {}
bool spiSetBusInstance(extDevice_t *, uint32_t) { return false; }
void spiSetClkDivisor(const extDevice_t *, uint16_t) {}
uint16_t spiCalculateDivider(uint32_t) { return 2; }
void spiReadRegBuf(const extDevice_t *, uint8_t, uint8_t *, uint8_t) {}
void spiPreinitRegister(ioTag_t, const uint8_t, const uint8_t) {}
void spiPreinitByTag(ioTag_t) {}
bool m25p16_detect(flashDevice_t *, uint32_t) { return false; }
}

class FlashNoDeviceTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        flashConfig_t config;
        memset(&config, 0, sizeof(config));
        ASSERT_FALSE(flashInit(&config));
    }
};

// Callers loop until these are true
TEST_F(FlashNoDeviceTest, IsReady)
{
    EXPECT_TRUE(flashIsReady());
    EXPECT_TRUE(flashWaitForReady());
}

TEST_F(FlashNoDeviceTest, ReportsNoCapabilities)
{
    EXPECT_FALSE(flashEraseCompletelySupported());
    EXPECT_FALSE(flashSuspendSupported());
    EXPECT_FALSE(flashIsSuspended());
    EXPECT_EQ(0u, flashGetGeometry()->totalSize);
    EXPECT_EQ(nullptr, flashPartitionFindByType(FLASH_PARTITION_TYPE_FLASHFS));
}

TEST_F(FlashNoDeviceTest, ReadsAndWritesNothing)
{
    uint8_t buffer[4] = { 1, 2, 3, 4 };
    const uint8_t *buffers[] = { buffer };
    uint32_t sizes[] = { sizeof(buffer) };

    EXPECT_EQ(0, flashReadBytes(0, buffer, sizeof(buffer)));
    EXPECT_EQ(1, buffer[0]);

    flashPageProgramBegin(0, NULL);
    EXPECT_EQ(0u, flashPageProgramContinue(buffers, sizes, 1));
    flashPageProgramFinish();
    flashPageProgram(0, buffer, sizeof(buffer), NULL);
    flashFlush();
}

TEST_F(FlashNoDeviceTest, EraseAndSuspendDoNothing)
{
    flashEraseSector(0);
    flashEraseCompletely();
    flashSuspend();
    flashResume();
}
