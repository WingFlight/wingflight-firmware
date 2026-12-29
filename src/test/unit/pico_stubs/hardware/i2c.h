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

// A DW_apb_i2c controller with one slave behind it, as far as
// drivers/bus_i2c_pico.c uses it. Time passes when the driver looks at it.

#pragma once

#include <deque>
#include <cstdint>

#define I2C_IC_INTR_STAT_R_RX_OVER_BITS  (1u << 1)
#define I2C_IC_INTR_STAT_R_RX_FULL_BITS  (1u << 2)
#define I2C_IC_INTR_STAT_R_TX_OVER_BITS  (1u << 3)
#define I2C_IC_INTR_STAT_R_TX_ABRT_BITS  (1u << 6)
#define I2C_IC_INTR_STAT_R_STOP_DET_BITS (1u << 9)
#define I2C_IC_DATA_CMD_DAT_BITS         0xffu
#define I2C_IC_DATA_CMD_CMD_BITS         (1u << 8)
#define I2C_IC_DATA_CMD_STOP_BITS        (1u << 9)
#define I2C_IC_DATA_CMD_RESTART_BITS     (1u << 10)
#define I2C_IC_STATUS_ACTIVITY_BITS      1u

enum fakeI2cReg_e { R_ENABLE, R_TAR, R_INTR_MASK, R_INTR_STAT, R_DATA_CMD, R_RXFLR, R_RX_TL, R_STATUS,
    R_CLR_INTR, R_CLR_TX_ABRT, R_CLR_TX_OVER, R_CLR_RX_OVER, R_CLR_STOP_DET };

struct i2c_hw_t;

struct fakeI2cPort_t {
    i2c_hw_t *owner;
    fakeI2cReg_e id;
    operator uint32_t() const;
    uint32_t read() const { return *this; }
    fakeI2cPort_t &operator=(uint32_t value);
};

struct i2c_hw_t {
#define R(name, id) fakeI2cPort_t name = { this, id }
    R(enable, R_ENABLE); R(tar, R_TAR); R(intr_mask, R_INTR_MASK); R(intr_stat, R_INTR_STAT);
    R(data_cmd, R_DATA_CMD); R(rxflr, R_RXFLR); R(rx_tl, R_RX_TL); R(status, R_STATUS);
    R(clr_intr, R_CLR_INTR); R(clr_tx_abrt, R_CLR_TX_ABRT); R(clr_tx_over, R_CLR_TX_OVER);
    R(clr_rx_over, R_CLR_RX_OVER); R(clr_stop_det, R_CLR_STOP_DET);
#undef R

    std::deque<uint32_t> tx;
    std::deque<uint8_t> rx;
    uint32_t raw = 0, mask = 0, rxTl = 0;
    bool active = false;

    // The slave: a register file that counts its address up
    uint8_t memory[256] = {};
    uint8_t pointer = 0;
    bool pointerSet = false;
    bool present = true;
    bool stuck = false; // something holds SCL low
    unsigned restarts = 0, stops = 0, reads = 0;

    uint32_t pending() const
    {
        const uint32_t full = rx.size() > rxTl ? I2C_IC_INTR_STAT_R_RX_FULL_BITS : 0;
        return (raw | full) & mask;
    }

    void queue(uint32_t cmd)
    {
        if (tx.size() >= 16) {
            raw |= I2C_IC_INTR_STAT_R_TX_OVER_BITS;
            return;
        }
        tx.push_back(cmd);
        active = true;
    }

    // One byte on the bus
    void step()
    {
        if (stuck || tx.empty()) {
            return;
        }
        if (!present) {
            tx.clear();
            raw |= I2C_IC_INTR_STAT_R_TX_ABRT_BITS | I2C_IC_INTR_STAT_R_STOP_DET_BITS;
            active = false;
            return;
        }
        const uint32_t cmd = tx.front();
        tx.pop_front();
        restarts += !!(cmd & I2C_IC_DATA_CMD_RESTART_BITS);
        if (cmd & I2C_IC_DATA_CMD_CMD_BITS) {
            reads++;
            if (rx.size() >= 16) {
                raw |= I2C_IC_INTR_STAT_R_RX_OVER_BITS;
            } else {
                rx.push_back(memory[pointer++]);
            }
        } else if (!pointerSet) {
            pointer = cmd;
            pointerSet = true;
        } else {
            memory[pointer++] = cmd;
        }
        if (cmd & I2C_IC_DATA_CMD_STOP_BITS) {
            raw |= I2C_IC_INTR_STAT_R_STOP_DET_BITS;
            pointerSet = false;
            active = false;
            stops++;
        }
    }
};

struct i2c_inst_t {
    i2c_hw_t *hw;
};

extern i2c_inst_t fakeI2c[2];

// The driver discards what it reads from these, which would not count as a read
#define clr_intr clr_intr.read()
#define clr_tx_abrt clr_tx_abrt.read()
#define clr_tx_over clr_tx_over.read()
#define clr_rx_over clr_rx_over.read()
#define clr_stop_det clr_stop_det.read()

#define i2c0 (&fakeI2c[0])
#define i2c1 (&fakeI2c[1])
