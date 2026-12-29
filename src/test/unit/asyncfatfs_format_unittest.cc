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

// Formatting of blank SD cards on mount, against a card kept in memory

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include <array>
#include <map>

extern "C" {
#include "platform.h"
#include "drivers/sdcard.h"
#include "io/asyncfatfs/asyncfatfs.h"
#include "io/asyncfatfs/fat_standard.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

typedef std::array<uint8_t, 512> sector_t;

static std::map<uint32_t, sector_t> card;
static uint8_t erasedValue;
static sdcardMetadata_t metadata;
static uint32_t writeCount;
static uint32_t writesUntilPowerLoss;

static struct {
    bool active;
    bool write;
    uint32_t block;
    uint8_t *buffer;
    sdcard_operationCompleteCallback_c callback;
    uint32_t callbackData;
} operation;

static sector_t readSector(uint32_t block)
{
    auto it = card.find(block);
    if (it != card.end()) {
        return it->second;
    }
    sector_t sector;
    sector.fill(erasedValue);
    return sector;
}

static uint32_t u32(const sector_t &s, unsigned offset)
{
    return s[offset] | s[offset + 1] << 8 | s[offset + 2] << 16 | (uint32_t)s[offset + 3] << 24;
}

extern "C" {
const sdcardMetadata_t *sdcard_getMetadata(void) { return &metadata; }
void sdcard_setProfilerCallback(sdcard_profilerCallback_c) {}
bool sdcard_isFunctional(void) { return true; }
bool sdcard_isInserted(void) { return true; }
bool sdcard_isInitialized(void) { return true; }

bool sdcard_poll(void)
{
    if (operation.active) {
        operation.active = false;
        if (operation.write) {
            writeCount++;
            if (writesUntilPowerLoss) {
                writesUntilPowerLoss--;
                memcpy(card[operation.block].data(), operation.buffer, 512);
            }
        } else {
            memcpy(operation.buffer, readSector(operation.block).data(), 512);
        }
        if (operation.callback) {
            operation.callback(operation.write ? SDCARD_BLOCK_OPERATION_WRITE : SDCARD_BLOCK_OPERATION_READ,
                operation.block, operation.buffer, operation.callbackData);
        }
    }
    return true;
}

bool sdcard_readBlock(uint32_t block, uint8_t *buffer, sdcard_operationCompleteCallback_c callback, uint32_t callbackData)
{
    if (operation.active) {
        return false;
    }
    EXPECT_LT(block, metadata.numBlocks);
    operation = { true, false, block, buffer, callback, callbackData };
    return true;
}

sdcardOperationStatus_e sdcard_beginWriteBlocks(uint32_t, uint32_t) { return SDCARD_OPERATION_SUCCESS; }

sdcardOperationStatus_e sdcard_writeBlock(uint32_t block, uint8_t *buffer, sdcard_operationCompleteCallback_c callback, uint32_t callbackData)
{
    if (operation.active) {
        return SDCARD_OPERATION_BUSY;
    }
    EXPECT_LT(block, metadata.numBlocks);
    operation = { true, true, block, buffer, callback, callbackData };
    return SDCARD_OPERATION_IN_PROGRESS;
}
}

static const uint32_t MIB = 2048; // sectors

class AsyncfatfsFormatTest : public ::testing::Test {
protected:
    bool sawFormatting;

    void insert(uint32_t numBlocks, uint8_t erased = 0)
    {
        card.clear();
        erasedValue = erased;
        memset(&metadata, 0, sizeof(metadata));
        metadata.numBlocks = numBlocks;
        metadata.productSerial = 0x12345678;
    }

    afatfsFilesystemState_e mount(uint32_t writesBeforePowerLoss = UINT32_MAX)
    {
        afatfs_destroy(true);
        memset(&operation, 0, sizeof(operation));
        writeCount = 0;
        writesUntilPowerLoss = writesBeforePowerLoss;
        sawFormatting = false;

        afatfs_init();
        for (int i = 0; i < 3000000 && writesUntilPowerLoss; i++) {
            afatfs_poll();
            sawFormatting = sawFormatting || afatfs_isFormatting();
            const afatfsFilesystemState_e state = afatfs_getFilesystemState();
            if (state == AFATFS_FILESYSTEM_STATE_READY || state == AFATFS_FILESYSTEM_STATE_FATAL) {
                return state;
            }
        }
        return afatfs_getFilesystemState();
    }

    // The volume must hold together for any FAT32 driver, not only ours
    void checkVolume(void)
    {
        const sector_t mbr = readSector(0);
        ASSERT_EQ(0x55, mbr[510]);
        ASSERT_EQ(0xAA, mbr[511]);
        ASSERT_EQ(MBR_PARTITION_TYPE_FAT32_LBA, mbr[446 + 4]);
        const uint32_t start = u32(mbr, 446 + 8);
        const uint32_t size = u32(mbr, 446 + 12);
        ASSERT_EQ(metadata.numBlocks, start + size);

        const sector_t boot = readSector(start);
        ASSERT_EQ(0x55, boot[510]);
        ASSERT_EQ(0xAA, boot[511]);
        ASSERT_EQ(512, boot[11] | boot[12] << 8);
        const uint32_t sectorsPerCluster = boot[13];
        const uint32_t reserved = boot[14] | boot[15] << 8;
        ASSERT_EQ(2, boot[16]);
        ASSERT_EQ(start, u32(boot, 28));
        ASSERT_EQ(size, u32(boot, 32));
        const uint32_t fatSectors = u32(boot, 36);
        ASSERT_EQ(2u, u32(boot, 44));
        ASSERT_EQ(0, memcmp(&boot[82], "FAT32   ", 8));

        // FAT32 by cluster count, and a FAT with an entry for each cluster
        const uint32_t clusters = (size - reserved - 2 * fatSectors) / sectorsPerCluster;
        ASSERT_GE(clusters, 65525u);
        ASSERT_GE(fatSectors * 128, clusters + 2);
        ASSERT_EQ(0u, sectorsPerCluster & (sectorsPerCluster - 1));

        ASSERT_EQ(boot, readSector(start + 6));
        const sector_t info = readSector(start + 1);
        ASSERT_EQ(0x41615252u, u32(info, 0));
        ASSERT_EQ(0x61417272u, u32(info, 484));
        ASSERT_EQ(0xAA550000u, u32(info, 508));

        for (uint32_t fat = 0; fat < 2; fat++) {
            const sector_t first = readSector(start + reserved + fat * fatSectors);
            ASSERT_EQ(0x0FFFFFF8u, u32(first, 0));
            ASSERT_EQ(0x0FFFFFFFu, u32(first, 8) & 0x0FFFFFFF);
        }
    }
};

TEST_F(AsyncfatfsFormatTest, BlankCardsAreFormattedAndMounted)
{
    for (uint8_t erased : { 0x00, 0xFF }) {
        for (uint32_t blocks : { 64 * MIB, 512 * MIB, 4096 * MIB }) {
            insert(blocks, erased);
            ASSERT_EQ(AFATFS_FILESYSTEM_STATE_READY, mount()) << blocks;
            EXPECT_TRUE(sawFormatting);
            EXPECT_FALSE(afatfs_isFormatting());
            checkVolume();
            if (HasFatalFailure()) return;
        }
    }
}

TEST_F(AsyncfatfsFormatTest, AFormattedCardIsNotFormattedAgain)
{
    insert(512 * MIB);
    ASSERT_EQ(AFATFS_FILESYSTEM_STATE_READY, mount());
    const sector_t mbr = readSector(0);

    ASSERT_EQ(AFATFS_FILESYSTEM_STATE_READY, mount());
    EXPECT_FALSE(sawFormatting);
    EXPECT_EQ(mbr, readSector(0));
}

// The erased 0xFF of the old contents may not show up as files or clusters
TEST_F(AsyncfatfsFormatTest, FatsAreClearedOnACardErasedToOnes)
{
    insert(128 * MIB, 0xFF);
    ASSERT_EQ(AFATFS_FILESYSTEM_STATE_READY, mount());

    const uint32_t start = u32(readSector(0), 446 + 8);
    const sector_t boot = readSector(start);
    const uint32_t reserved = boot[14] | boot[15] << 8;
    const uint32_t fatSectors = u32(boot, 36);
    for (uint32_t i = 0; i < 2 * fatSectors + boot[13]; i++) {
        ASSERT_TRUE(card.count(start + reserved + i)) << i;
    }
}

static void expectUntouched(const std::map<uint32_t, sector_t> &before)
{
    EXPECT_EQ(0u, writeCount);
    EXPECT_TRUE(before == card);
}

// Anything in sector 0 may be the user's data
TEST_F(AsyncfatfsFormatTest, OtherContentIsLeftAlone)
{
    for (int kind = 0; kind < 4; kind++) {
        insert(512 * MIB, kind == 3 ? 0xFF : 0x00);
        sector_t &sector = card[0];
        sector.fill(kind == 3 ? 0xFF : 0x00);
        switch (kind) {
        case 0: // partitions we do not support (NTFS/exFAT)
            sector[446 + 4] = 0x07;
            sector[510] = 0x55;
            sector[511] = 0xAA;
            break;
        case 1: // an encrypted volume over the whole card, no boot signature
            memcpy(sector.data(), "LUKS\xba\xbe", 6);
            break;
        case 2: // an MBR with a bit of its signature lost on the way
            sector[446 + 4] = MBR_PARTITION_TYPE_FAT32_LBA;
            sector[510] = 0x55;
            sector[511] = 0xA8;
            break;
        case 3: // blank but for one byte
            sector[100] = 0xFE;
            break;
        }
        const auto before = card;

        EXPECT_EQ(AFATFS_FILESYSTEM_STATE_FATAL, mount()) << kind;
        EXPECT_FALSE(sawFormatting) << kind;
        expectUntouched(before);
    }
}

TEST_F(AsyncfatfsFormatTest, CardsTooSmallForFat32AreLeftAlone)
{
    // Just past the partition start, less than the reserved area, too few clusters
    for (uint32_t blocks : { 0u, 1u, 8192u, 8193u, 8200u, 8224u, 8225u, 16 * MIB }) {
        insert(blocks);
        if (blocks == 0) {
            metadata.numBlocks = 1; // the MBR itself is still read
        }
        EXPECT_EQ(AFATFS_FILESYSTEM_STATE_FATAL, mount()) << blocks;
        EXPECT_EQ(0u, writeCount) << blocks;
    }
}

// The MBR is written last, so a card losing power on the way is formatted again
TEST_F(AsyncfatfsFormatTest, PowerLossDuringTheFormat)
{
    for (uint32_t writes : { 1u, 2u, 10u, 200u, 1000u }) {
        insert(512 * MIB);
        mount(writes);
        ASSERT_EQ(writes, card.size());
        ASSERT_EQ(0u, card.count(0)) << writes;

        ASSERT_EQ(AFATFS_FILESYSTEM_STATE_READY, mount()) << writes;
        EXPECT_TRUE(sawFormatting);
        checkVolume();
        if (HasFatalFailure()) return;
    }
}
