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

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include <atomic>
#include <thread>

extern "C" {
#include "platform.h"
#include "drivers/multicore_ringbuffer.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define CAPACITY 16

static uint8_t storage[CAPACITY + 1];

static multicoreRingBuffer_t makeRing(uint16_t start)
{
    multicoreRingBuffer_t rb = MULTICORE_RINGBUFFER_INIT(storage, CAPACITY);
    rb.head = rb.tail = start;
    memset(storage, 0xEE, sizeof(storage));
    return rb;
}

TEST(MulticoreRingBufferTest, EveryByteOfTheCapacityIsUsable)
{
    // Also with the 16 bit indices about to wrap
    for (uint16_t start : { 0, 5, 0xFFF8 }) {
        multicoreRingBuffer_t rb = makeRing(start);
        uint8_t byte;

        EXPECT_FALSE(multicoreRingBufferPop(&rb, &byte));
        for (int i = 0; i < CAPACITY; i++) {
            EXPECT_EQ(CAPACITY - i, multicoreRingBufferBytesFree(&rb));
            EXPECT_TRUE(multicoreRingBufferPush(&rb, i));
        }
        EXPECT_FALSE(multicoreRingBufferPush(&rb, 99));
        EXPECT_EQ(CAPACITY, multicoreRingBufferBytesUsed(&rb));

        for (int i = 0; i < CAPACITY; i++) {
            ASSERT_TRUE(multicoreRingBufferPop(&rb, &byte));
            EXPECT_EQ(i, byte);
        }
        EXPECT_FALSE(multicoreRingBufferPop(&rb, &byte));
        EXPECT_EQ(0xEE, storage[CAPACITY]);
    }
}

TEST(MulticoreRingBufferTest, BulkPushWrapsAndTakesOnlyWhatFits)
{
    multicoreRingBuffer_t rb = makeRing(10);
    uint8_t data[CAPACITY + 4];
    for (unsigned i = 0; i < sizeof(data); i++) {
        data[i] = i;
    }

    EXPECT_EQ(CAPACITY, multicoreRingBufferPushBuf(&rb, data, sizeof(data)));
    EXPECT_EQ(0, multicoreRingBufferPushBuf(&rb, data, 1));
    EXPECT_EQ(0xEE, storage[CAPACITY]);

    // Comes back in two runs, split where the storage wraps
    const uint8_t *run;
    ASSERT_EQ(CAPACITY - 10, multicoreRingBufferPeekRun(&rb, &run));
    EXPECT_EQ(0, memcmp(run, data, CAPACITY - 10));
    multicoreRingBufferConsume(&rb, CAPACITY - 10);
    ASSERT_EQ(10, multicoreRingBufferPeekRun(&rb, &run));
    EXPECT_EQ(0, memcmp(run, data + CAPACITY - 10, 10));
    multicoreRingBufferConsume(&rb, 10);
    EXPECT_EQ(0, multicoreRingBufferPeekRun(&rb, &run));
}

TEST(MulticoreRingBufferTest, APartlyAcceptedRunIsOfferedAgain)
{
    multicoreRingBuffer_t rb = makeRing(0);
    const uint8_t data[] = { 1, 2, 3, 4, 5 };
    const uint8_t *run;

    multicoreRingBufferPushBuf(&rb, data, sizeof(data));
    ASSERT_EQ(5, multicoreRingBufferPeekRun(&rb, &run));
    ASSERT_EQ(5, multicoreRingBufferPeekRun(&rb, &run)); // peeking consumes nothing
    multicoreRingBufferConsume(&rb, 2);
    ASSERT_EQ(3, multicoreRingBufferPeekRun(&rb, &run));
    EXPECT_EQ(3, run[0]);
}

// A producer and a consumer thread, over many index wraps: nothing may be
// lost, repeated or reordered
TEST(MulticoreRingBufferTest, StallIsAConsumerThatTakesNothing)
{
    uint8_t buffer[8];
    multicoreRingBuffer_t rb = MULTICORE_RINGBUFFER_INIT(buffer, sizeof(buffer));
    multicoreRingStall_t stall = {};
    uint32_t now = 0xffffff00;  // about to wrap
    uint8_t byte;

    // Idle for however long is no stall, nor is data that was just queued
    EXPECT_FALSE(multicoreRingBufferStalled(&rb, &stall, now, 1000));
    now += 5000;
    EXPECT_FALSE(multicoreRingBufferStalled(&rb, &stall, now, 1000));
    multicoreRingBufferPush(&rb, 1);
    multicoreRingBufferPush(&rb, 2);
    EXPECT_FALSE(multicoreRingBufferStalled(&rb, &stall, now + 1000, 1000));
    EXPECT_TRUE(multicoreRingBufferStalled(&rb, &stall, now + 1001, 1000));

    // It stays one, also across a wrap of the clock, until something is taken
    for (int i = 0; i < 10; i++) {
        now += 0x30000000;
        EXPECT_TRUE(multicoreRingBufferStalled(&rb, &stall, now, 1000));
    }
    multicoreRingBufferPop(&rb, &byte);
    EXPECT_FALSE(multicoreRingBufferStalled(&rb, &stall, now, 1000));
    EXPECT_TRUE(multicoreRingBufferStalled(&rb, &stall, now + 1001, 1000));
}

TEST(MulticoreRingBufferTest, StreamBetweenTwoThreads)
{
    static uint8_t buffer[64];
    static multicoreRingBuffer_t rb = MULTICORE_RINGBUFFER_INIT(buffer, sizeof(buffer));
    const uint32_t total = 300000;

    std::thread producer([&] {
        uint32_t sent = 0;
        while (sent < total) {
            uint8_t chunk[23];
            const uint16_t count = (total - sent < sizeof(chunk)) ? total - sent : sizeof(chunk);
            for (uint16_t i = 0; i < count; i++) {
                chunk[i] = (sent + i) % 251;
            }
            const uint16_t taken = multicoreRingBufferPushBuf(&rb, chunk, count);
            if (!taken) {
                std::this_thread::yield();
            }
            sent += taken;
        }
    });

    uint32_t received = 0, wrong = 0;
    while (received < total) {
        const uint8_t *run;
        const uint16_t count = multicoreRingBufferPeekRun(&rb, &run);
        if (!count) {
            std::this_thread::yield();
        }
        for (uint16_t i = 0; i < count; i++) {
            wrong += run[i] != (received + i) % 251;
        }
        multicoreRingBufferConsume(&rb, count);
        received += count;
    }
    producer.join();

    EXPECT_EQ(0u, wrong);
    EXPECT_EQ(0, multicoreRingBufferBytesUsed(&rb));
}
