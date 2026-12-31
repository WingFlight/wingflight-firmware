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
#include <string.h>

extern "C" {
#include "platform.h"
}

// The driver works on registers that act when they are read or written, so it
// is compiled right here, against the controller in pico_stubs/hardware/i2c.h.
#undef USE_SOFT_I2C
#undef USE_I2C
#undef USE_I2C_DEVICE_0
#undef USE_I2C_DEVICE_1
#define USE_I2C
#define USE_I2C_DEVICE_0
#define USE_I2C_DEVICE_1

extern "C" {
#include "common/maths.h"
#include "common/time.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_i2c_impl.h"
#include "drivers/bus_i2c_utils.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "drivers/nvic.h"
#include "drivers/time.h"
#include "pg/bus_i2c.h"
}

#include "hardware/i2c.h"

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define I2C_INST(reg) ((i2c_inst_t *)(reg))
#define GPIO_FUNC_I2C 3
#define I2C0_IRQ 36
#define I2C1_IRQ 37
#ifndef NVIC_PRIO_I2C_EV
#define NVIC_PRIO_I2C_EV 0
#endif

static i2c_hw_t fakeHw[2];
i2c_inst_t fakeI2c[2] = { { &fakeHw[0] }, { &fakeHw[1] } };

static void (*irqHandlers[2])(void);
static uint32_t nowUs;
static int unsticks;

static void gpio_set_function(unsigned, int) {}
static void gpio_pull_up(unsigned) {}
static void irq_set_priority(unsigned, int) {}
static void irq_set_enabled(unsigned, bool) {}
static void irq_set_exclusive_handler(unsigned num, void (*handler)(void)) { irqHandlers[num - I2C0_IRQ] = handler; }

// Resets the controller, not the slave
static void i2c_init(i2c_inst_t *i2c, unsigned)
{
    i2c_hw_t *hw = i2c->hw;
    hw->tx.clear();
    hw->rx.clear();
    hw->raw = hw->mask = 0;
    hw->active = hw->pointerSet = false;
}

extern "C" {
// Tag n is GPIO n - 1
IO_t IOGetByTag(ioTag_t tag) { return (IO_t)(uintptr_t)tag; }
int IO_GPIOPinIdx(IO_t io) { return (int)(uintptr_t)io - 1; }
uint16_t IO_Pin(IO_t io) { return (int)(uintptr_t)io - 1; }
bool IORead(IO_t) { return !fakeHw[0].stuck; }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}
bool i2cUnstick(IO_t, IO_t) { unsticks++; return true; }

// The driver looks at the clock whenever it waits: let one byte go by
timeUs_t microsISR(void)
{
    nowUs += 25;
    for (int i = 0; i < 2; i++) {
        fakeHw[i].step();
        for (int n = 0; irqHandlers[i] && fakeHw[i].pending(); n++) {
            if (n == 10) {
                ADD_FAILURE() << "interrupt storm";
                fakeHw[i].mask = 0;
                break;
            }
            irqHandlers[i]();
        }
    }
    return nowUs;
}

#include "drivers/bus_i2c_pico.c"
}

fakeI2cPort_t::operator uint32_t() const
{
    i2c_hw_t *hw = owner;
    uint32_t value = 0;

    switch (id) {
    case R_INTR_STAT: return hw->pending();
    case R_RXFLR: return hw->rx.size();
    case R_STATUS: return hw->active;
    case R_CLR_INTR: hw->raw = 0; break;
    case R_CLR_TX_ABRT: hw->raw &= ~I2C_IC_INTR_STAT_R_TX_ABRT_BITS; break;
    case R_CLR_TX_OVER: hw->raw &= ~I2C_IC_INTR_STAT_R_TX_OVER_BITS; break;
    case R_CLR_RX_OVER: hw->raw &= ~I2C_IC_INTR_STAT_R_RX_OVER_BITS; break;
    case R_CLR_STOP_DET: hw->raw &= ~I2C_IC_INTR_STAT_R_STOP_DET_BITS; break;
    case R_DATA_CMD:
        if (hw->rx.empty()) {
            ADD_FAILURE() << "read from an empty FIFO";
        } else {
            value = hw->rx.front();
            hw->rx.pop_front();
        }
        break;
    default: break;
    }
    return value;
}

fakeI2cPort_t &fakeI2cPort_t::operator=(uint32_t value)
{
    switch (id) {
    case R_ENABLE: if (!value) { owner->tx.clear(); owner->rx.clear(); } break;
    case R_INTR_MASK: owner->mask = value; break;
    case R_RX_TL: owner->rxTl = value; break;
    case R_DATA_CMD: owner->queue(value); break;
    default: break;
    }
    return *this;
}

class I2cPicoTest : public ::testing::Test {
protected:
    i2c_hw_t &hw = fakeHw[0];
    uint8_t buf[300];

    void SetUp() override
    {
        // Bus 1 on GPIO 4/5, bus 2 without pins
        i2cConfig_t config[I2CDEV_COUNT] = {};
        config[0].ioTagSda = 5;
        config[0].ioTagScl = 6;
        config[0].clockSpeed = 400;

        for (i2c_hw_t &h : fakeHw) {
            h.present = true;
            h.stuck = false;
            h.restarts = h.stops = h.reads = 0;
            for (int i = 0; i < 256; i++) {
                h.memory[i] = i ^ 0x5a;
            }
        }
        memset(buf, 0xee, sizeof(buf));
        i2cPinConfigure(config);
        i2cInit(I2CDEV_0);
        i2cInit(I2CDEV_1);
        unsticks = 0;
    }
};

TEST_F(I2cPicoTest, ReadsExactlyWhatWasAskedFor)
{
    for (int len = 1; len <= 255; len++) {
        SCOPED_TRACE(len);
        memset(buf, 0xee, sizeof(buf));
        hw.restarts = hw.stops = hw.reads = 0;

        ASSERT_TRUE(i2cRead(I2CDEV_0, 0x76, 0x10, len, buf));
        for (int i = 0; i < len; i++) {
            ASSERT_EQ((uint8_t)((0x10 + i) ^ 0x5a), buf[i]) << i;
        }
        ASSERT_EQ(0xee, buf[len]);
        ASSERT_EQ((unsigned)len, hw.reads);
        ASSERT_EQ(1u, hw.restarts);
        ASSERT_EQ(1u, hw.stops);
    }
}

TEST_F(I2cPicoTest, Writes)
{
    uint8_t data[15];
    for (int i = 0; i < 15; i++) {
        data[i] = 100 + i;
    }

    EXPECT_TRUE(i2cWrite(I2CDEV_0, 0x76, 0x20, 0x42));
    EXPECT_EQ(0x42, hw.memory[0x20]);

    EXPECT_TRUE(i2cWriteBuffer(I2CDEV_0, 0x76, 0x30, 15, data));
    while (i2cBusy(I2CDEV_0, NULL)) {}
    EXPECT_EQ(0, memcmp(&hw.memory[0x30], data, 15));

    EXPECT_FALSE(i2cWriteBuffer(I2CDEV_0, 0x76, 0x30, 16, data));   // more than the FIFO holds
}

TEST_F(I2cPicoTest, MissingDeviceIsAnError)
{
    const uint16_t errors = i2cGetErrorCounter();
    bool error = false;

    hw.present = false;
    EXPECT_FALSE(i2cRead(I2CDEV_0, 0x76, 0xd0, 1, buf));
    EXPECT_FALSE(i2cWrite(I2CDEV_0, 0x76, 0xd0, 1));
    EXPECT_EQ(0xee, buf[0]);

    EXPECT_TRUE(i2cReadBuffer(I2CDEV_0, 0x76, 0xd0, 40, buf));
    while (i2cBusy(I2CDEV_0, &error)) {}
    EXPECT_TRUE(error);
    EXPECT_EQ(errors + 3, i2cGetErrorCounter());

    // and does not stick to the next transfer
    hw.present = true;
    EXPECT_TRUE(i2cRead(I2CDEV_0, 0x76, 0xd0, 1, buf));
    EXPECT_FALSE(i2cBusy(I2CDEV_0, &error));
    EXPECT_FALSE(error);
}

TEST_F(I2cPicoTest, HeldBusTimesOut)
{
    hw.stuck = true;
    const uint32_t startUs = nowUs;
    EXPECT_FALSE(i2cRead(I2CDEV_0, 0x76, 0, 6, buf));
    EXPECT_LT(nowUs - startUs, 15000u);
    EXPECT_EQ(0, unsticks);     // no use while SCL is held

    hw.stuck = false;
    EXPECT_TRUE(i2cRead(I2CDEV_0, 0x76, 0, 6, buf));
}

TEST_F(I2cPicoTest, TransferInProgressIsNotDisturbed)
{
    EXPECT_TRUE(i2cReadBuffer(I2CDEV_0, 0x76, 0, 40, buf));
    EXPECT_FALSE(i2cReadBuffer(I2CDEV_0, 0x76, 0, 1, &buf[100]));
    while (i2cBusy(I2CDEV_0, NULL)) {}
    EXPECT_EQ(39 ^ 0x5a, buf[39]);
    EXPECT_EQ(0xee, buf[100]);
}

TEST_F(I2cPicoTest, BusWithoutPinsFailsAtOnce)
{
    const uint32_t startUs = nowUs;
    EXPECT_FALSE(i2cRead(I2CDEV_1, 0x76, 0, 1, buf));
    EXPECT_FALSE(i2cWrite(I2CDEV_1, 0x76, 0, 1));
    EXPECT_FALSE(i2cBusy(I2CDEV_1, NULL));
    EXPECT_FALSE(i2cRead(I2CINVALID, 0x76, 0, 1, buf));
    EXPECT_EQ(startUs, nowUs);
}
