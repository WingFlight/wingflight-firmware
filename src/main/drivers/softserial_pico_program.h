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

// The PIO programs of the RP2350 soft serial and what goes through their
// FIFOs, apart from the driver so that the host tests can run them.
//
// Both programs count the bits between the start and the (last) stop bit with
// scratch register Y, preloaded with that count - 1: 8 data bits, then the
// parity bit and, when sending, any second stop bit.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "drivers/serial.h"

#define SOFTSERIAL_PIO_CYCLES_PER_BIT 8

// Based on pico-examples uart_tx.pio / uart_rx.pio

// The stop bit is an instruction of its own rather than the side-set/delay of
// the `pull` (as in pico-examples), so that "PC back at the pull" means the
// frame is really over: the last `jmp x--` falls through to the next address
// while its own delay cycles are still running, so with the stop bit folded
// into the pull the PC already read 0 for most of the last bit. The BIDIR
// turnaround releases the wire on that PC test - it let go during bit 7, and
// a 0 in bit 7 (wire high on an inverted line) was left floating high with no
// stop bit, corrupting the frame's last byte (seen on FBUS checksums).
// Still exactly one bit time per bit back to back: 7 cycles of stop bit here
// plus the 1-cycle pull, which keeps driving the stop level.
static const uint16_t uart_tx_program_instructions[] = {
            //     .wrap_target
    0x98a0, //  0: pull   block           side 1       ; idle (stop level) wait / last 1/8 of stop bit
    0xb722, //  1: mov    x, y            side 0 [7]   ; start bit
    0x6001, //  2: out    pins, 1                      ; bits, LSB first
    0x0642, //  3: jmp    x--, 2                 [6]
    0xbe42, //  4: nop                    side 1 [6]   ; stop bit
            //     .wrap
};

static const uint16_t uart_rx_program_instructions[] = {
            //     .wrap_target
    0x2020, //  0: wait   0 pin, 0                     ; start bit falling edge
    0xaa22, //  1: mov    x, y                   [10]  ; centre of first data bit
    0x4001, //  2: in     pins, 1                      ; sample the bits...
    0x0642, //  3: jmp    x--, 2                 [6]   ; ...8 cycles apart
    0x00c8, //  4: jmp    pin, 8                       ; good stop bit?
    0xc014, //  5: irq    nowait 4 rel                 ; no: flag framing error...
    0x20a0, //  6: wait   1 pin, 0                     ; ...and wait for line idle
    0x0000, //  7: jmp    0
    0x8020, //  8: push   block                        ; bits, last one in bit 31
            //     .wrap
};

static inline unsigned softSerialRxBits(portOptions_e options)
{
    return (options & SERIAL_PARITY_EVEN) ? 9 : 8;
}

static inline unsigned softSerialTxBits(portOptions_e options)
{
    return softSerialRxBits(options) + ((options & SERIAL_STOPBITS_2) ? 1 : 0);
}

static inline uint32_t softSerialTxWord(uint8_t byte, portOptions_e options)
{
    uint32_t word = byte;
    unsigned bits = 8;

    if (options & SERIAL_PARITY_EVEN) {
        word |= (uint32_t)__builtin_parity(byte) << bits++;
    }
    return word | (1U << bits); // second stop bit, not sent without SERIAL_STOPBITS_2
}

// False on a parity error
static inline bool softSerialRxByte(uint32_t word, portOptions_e options, uint8_t *byte)
{
    if (options & SERIAL_PARITY_EVEN) {
        *byte = word >> 23;
        return (uint32_t)__builtin_parity(*byte) == word >> 31;
    }
    *byte = word >> 24;
    return true;
}
