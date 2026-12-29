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
#include <vector>

extern "C" {
#include "platform.h"
#include "drivers/softserial_pico_program.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// Runs the PIO instructions the soft serial programs use, one cycle per tick
class PioSm {
public:
    PioSm(const uint16_t *program, unsigned length, unsigned sidesetBits, uint32_t y)
        : program(program), length(length), sidesetBits(sidesetBits), y(y) {}

    std::vector<uint32_t> txFifo, rxFifo;
    bool out = true;    // TX pin
    unsigned pc = 0;
    int framingErrors = 0;

    void tick(bool in)
    {
        if (delay) {
            delay--;
            return;
        }

        const uint16_t op = program[pc];
        const unsigned delaySide = (op >> 8) & 0x1f;
        const unsigned delayBits = 5 - sidesetBits;
        const unsigned arg1 = (op >> 5) & 7, arg2 = op & 0x1f;
        unsigned next = (pc + 1) % length;

        // Optional side-set: enable bit, then the value; also while stalled
        if (sidesetBits && (delaySide >> 4)) {
            out = (delaySide >> 3) & 1;
        }

        switch (op >> 13) {
        case 0: // JMP
            switch (arg1) {
            case 0: next = arg2; break;
            case 2: if (x--) next = arg2; break;
            case 6: if (in) next = arg2; break;
            default: ADD_FAILURE() << "jmp condition " << arg1;
            }
            break;
        case 1: // WAIT pin
            EXPECT_EQ(1u, arg1 & 3);
            if (in != (arg1 >> 2)) {
                return;
            }
            break;
        case 2: // IN pins, 1
            EXPECT_EQ(1u, (unsigned)(op & 0xff));
            isr = (isr >> 1) | ((uint32_t)in << 31);
            break;
        case 3: // OUT pins, 1
            EXPECT_EQ(1u, (unsigned)(op & 0xff));
            out = osr & 1;
            osr >>= 1;
            break;
        case 4:
            if (op & 0x80) { // PULL block
                if (txFifo.empty()) {
                    return;
                }
                osr = txFifo.front();
                txFifo.erase(txFifo.begin());
            } else { // PUSH block
                rxFifo.push_back(isr);
                isr = 0;
            }
            break;
        case 5: // MOV x, y or MOV y, y
            EXPECT_EQ(2u, (unsigned)(op & 0x1f));
            if (arg1 == 1) {
                x = y;
            }
            break;
        case 6: // IRQ nowait
            framingErrors++;
            break;
        default:
            ADD_FAILURE() << "instruction " << op;
        }
        pc = next;
        delay = delaySide & ((1 << delayBits) - 1);
    }

private:
    const uint16_t *program;
    unsigned length, sidesetBits;
    uint32_t x = 0, y, osr = 0, isr = 0;
    unsigned delay = 0;
};

static const portOptions_e formats[] = {
    (portOptions_e)0,
    SERIAL_STOPBITS_2,
    SERIAL_PARITY_EVEN,
    (portOptions_e)(SERIAL_PARITY_EVEN | SERIAL_STOPBITS_2),    // SBUS
};

static PioSm txSm(portOptions_e options)
{
    return PioSm(uart_tx_program_instructions, ARRAYLEN(uart_tx_program_instructions), 2, softSerialTxBits(options) - 1);
}

static PioSm rxSm(portOptions_e options)
{
    return PioSm(uart_rx_program_instructions, ARRAYLEN(uart_rx_program_instructions), 0, softSerialRxBits(options) - 1);
}

// The bits a UART puts on the wire for one byte, start to stop
static std::vector<bool> frame(uint8_t byte, portOptions_e options)
{
    std::vector<bool> bits = { false };
    bool parity = false;
    for (int i = 0; i < 8; i++) {
        bits.push_back((byte >> i) & 1);
        parity ^= (byte >> i) & 1;
    }
    if (options & SERIAL_PARITY_EVEN) {
        bits.push_back(parity);
    }
    bits.push_back(true);
    if (options & SERIAL_STOPBITS_2) {
        bits.push_back(true);
    }
    return bits;
}

TEST(SoftSerialPicoTest, TransmitsBackToBackFrames)
{
    for (portOptions_e options : formats) {
        PioSm sm = txSm(options);
        std::vector<bool> expected;
        for (int byte = 0; byte < 256; byte++) {
            sm.txFifo.push_back(softSerialTxWord(byte, options));
            for (bool bit : frame(byte, options)) {
                expected.insert(expected.end(), SOFTSERIAL_PIO_CYCLES_PER_BIT, bit);
            }
        }

        sm.tick(true); // the pull takes the last cycle of the previous stop bit
        for (size_t i = 0; i < expected.size(); i++) {
            sm.tick(true);
            ASSERT_EQ(expected[i], sm.out) << "options " << options << " cycle " << i;
        }
        EXPECT_EQ(0u, sm.pc);   // parked: the wire may be handed back
    }
}

TEST(SoftSerialPicoTest, ReceivesEveryByte)
{
    for (portOptions_e options : formats) {
        for (int percent : { 98, 100, 102 }) { // of the nominal bit time
            PioSm sm = rxSm(options);
            std::vector<bool> wire(20, true);
            double due = wire.size();
            for (int byte = 0; byte < 256; byte++) {
                for (bool bit : frame(byte, options)) {
                    due += SOFTSERIAL_PIO_CYCLES_PER_BIT * percent / 100.0;
                    while (wire.size() < due) {
                        wire.push_back(bit);
                    }
                }
            }
            wire.insert(wire.end(), 20, true);
            for (bool level : wire) {
                sm.tick(level);
            }

            SCOPED_TRACE(options);
            ASSERT_EQ(256u, sm.rxFifo.size()) << percent;
            EXPECT_EQ(0, sm.framingErrors);
            for (int i = 0; i < 256; i++) {
                uint8_t byte = 0;
                ASSERT_TRUE(softSerialRxByte(sm.rxFifo[i], options, &byte));
                ASSERT_EQ(i, byte);
            }
        }
    }
}

TEST(SoftSerialPicoTest, DropsDamagedBytes)
{
    const portOptions_e options = formats[3];
    for (int bad = 1; bad <= 10; bad++) { // data, parity and first stop bit
        PioSm sm = rxSm(options);
        std::vector<bool> bits = frame(0x0f, options);
        bits[bad] = !bits[bad];
        const std::vector<bool> good = frame(0xa5, options);
        bits.insert(bits.end(), 4, true);
        bits.insert(bits.end(), good.begin(), good.end());
        for (bool bit : bits) {
            for (int i = 0; i < SOFTSERIAL_PIO_CYCLES_PER_BIT; i++) {
                sm.tick(bit);
            }
        }

        std::vector<uint8_t> received;
        for (uint32_t word : sm.rxFifo) {
            uint8_t byte;
            if (softSerialRxByte(word, options, &byte)) {
                received.push_back(byte);
            }
        }
        EXPECT_EQ(std::vector<uint8_t>{ 0xa5 }, received) << "bit " << bad;
    }
}
